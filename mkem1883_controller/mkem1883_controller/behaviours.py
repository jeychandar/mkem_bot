from dataclasses import dataclass
from enum import Enum
import math
from typing import Dict, Tuple


class TaskPhase(Enum):
    ALIGN_A = 'ALIGN_A'
    LEG_A = 'LEG_A'
    STOP_MID = 'STOP_MID'
    ALIGN_B = 'ALIGN_B'
    LEG_B = 'LEG_B'
    END = 'END'


TURN_COMMANDS: Tuple[float, ...] = (
    -2.5, -2.0, -1.5, -1.0, -0.5, -0.25, -0.1, 0.0, 0.1, 0.25, 0.5, 1.0, 1.5, 2.0, 2.5
)
SPEED_COMMANDS: Tuple[float, ...] = (0.00, 0.05, 0.10, 0.15, 0.20)


@dataclass(frozen=True)
class ControllerConfig:
    heading_a_rad: float = math.pi          
    heading_b_rad: float = math.pi / 2.0    
    align_tol_rad: float = 0.04             
    align_hold_ticks: int = 2               
    leg_duration_s: float = 10.0
    mid_stop_duration_s: float = 2.5        
    end_hold_duration_s: float = 2.5        

    v_nominal: float = 0.20                 
    omega_max: float = 2.5                  

    kp_heading: float = 2.0               
    head_act_base: float = 0.25             
    head_act_max: float = 0.70             
    head_act_align: float = 0.90            
    head_err_sat_rad: float = math.pi / 2.0 
    sigma_vote_head: float = 0.65           
    sigma_vote_speed: float = 0.04          

    d_detect: float = 0.48                  
    d_crit: float = 0.15                    
    d_emergency_stop: float = 0.11          
    omega_avoid_min: float = 1.4            
    avoid_speed_reduction: float = 0.50     
    clear_hold_ticks: int = 10              
    sigma_vote_avoid: float = 0.75         

    sigma_vote_stop: float = 0.45          

    w_turn_stop: float = 4.0
    w_turn_avoid: float = 2.2
    w_turn_head: float = 1.0
    w_speed_stop: float = 4.0
    w_speed_avoid: float = 1.6
    w_speed_head: float = 1.0


@dataclass
class SensorState:
    sim_time: float
    yaw: float
    sonar_left: float
    sonar_front: float
    sonar_right: float
    odom_v: float
    odom_w: float


@dataclass
class BehaviourOutput:
    name: str
    v: float
    omega: float
    triggered: bool
    activation: float
    turn_votes: Dict[float, float]
    speed_votes: Dict[float, float]


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def gaussian_vote(commands: Tuple[float, ...], center: float, sigma: float,
                  scale: float = 1.0) -> Dict[float, float]:
    if scale <= 0.0:
        return {c: 0.0 for c in commands}
    two_var = 2.0 * sigma * sigma
    return {
        c: scale * (2.0 * math.exp(-((c - center) ** 2) / two_var) - 1.0)
        for c in commands
    }


class StopTimerBehaviour:

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg
        self.phase = TaskPhase.ALIGN_A
        self.phase_enter_time = None
        self.leg_timer_start = None
        self.align_counter = 0
        self.completed = False

    def target_heading(self) -> float:
        if self.phase in (TaskPhase.ALIGN_A, TaskPhase.LEG_A, TaskPhase.STOP_MID):
            return self.cfg.heading_a_rad
        return self.cfg.heading_b_rad

    def is_driving_phase(self) -> bool:
        return self.phase in (TaskPhase.LEG_A, TaskPhase.LEG_B)

    def update_pre(self, state: SensorState) -> None:
        if self.phase_enter_time is None:
            self.phase_enter_time = state.sim_time

        heading_err = abs(wrap_angle(self.target_heading() - state.yaw))

        if self.phase == TaskPhase.ALIGN_A:
            if heading_err <= self.cfg.align_tol_rad:
                self.align_counter += 1
            else:
                self.align_counter = 0
            if self.align_counter >= self.cfg.align_hold_ticks:
                self.phase = TaskPhase.LEG_A
                self.phase_enter_time = state.sim_time
                self.leg_timer_start = None
                self.align_counter = 0

        elif self.phase == TaskPhase.LEG_A:
            if (self.leg_timer_start is not None and
                    (state.sim_time - self.leg_timer_start) >= self.cfg.leg_duration_s - 1e-6):
                self.phase = TaskPhase.STOP_MID
                self.phase_enter_time = state.sim_time

        elif self.phase == TaskPhase.STOP_MID:
            if (state.sim_time - self.phase_enter_time) >= self.cfg.mid_stop_duration_s - 1e-6:
                self.phase = TaskPhase.ALIGN_B
                self.phase_enter_time = state.sim_time
                self.align_counter = 0

        elif self.phase == TaskPhase.ALIGN_B:
            if heading_err <= self.cfg.align_tol_rad:
                self.align_counter += 1
            else:
                self.align_counter = 0
            if self.align_counter >= self.cfg.align_hold_ticks:
                self.phase = TaskPhase.LEG_B
                self.phase_enter_time = state.sim_time
                self.leg_timer_start = None
                self.align_counter = 0

        elif self.phase == TaskPhase.LEG_B:
            if (self.leg_timer_start is not None and
                    (state.sim_time - self.leg_timer_start) >= self.cfg.leg_duration_s - 1e-6):
                self.phase = TaskPhase.END
                self.phase_enter_time = state.sim_time

        elif self.phase == TaskPhase.END:
            if (state.sim_time - self.phase_enter_time) >= self.cfg.end_hold_duration_s - 1e-6:
                self.completed = True

    def notify_command(self, state: SensorState, v_cmd: float) -> None:
        if self.phase in (TaskPhase.LEG_A, TaskPhase.LEG_B):
            if self.leg_timer_start is None and v_cmd > 1e-4:
                self.leg_timer_start = state.sim_time

    def evaluate(self, state: SensorState) -> BehaviourOutput:
        is_stop = self.phase in (TaskPhase.STOP_MID, TaskPhase.END)
        is_align = self.phase in (TaskPhase.ALIGN_A, TaskPhase.ALIGN_B)

        if is_stop:
            turn_votes = gaussian_vote(TURN_COMMANDS, 0.0, self.cfg.sigma_vote_stop, scale=1.0)
            speed_votes = {v: (1.0 if v == 0.0 else -1.0) for v in SPEED_COMMANDS}
            activation = 1.0
        elif is_align:
            turn_votes = {w: 0.0 for w in TURN_COMMANDS}
            speed_votes = {v: (1.0 if v == 0.0 else -1.0) for v in SPEED_COMMANDS}
            activation = 0.0
        else:
            turn_votes = {w: 0.0 for w in TURN_COMMANDS}
            speed_votes = {v: 0.0 for v in SPEED_COMMANDS}
            activation = 0.0

        return BehaviourOutput(
            name='stop_timer',
            v=0.0,
            omega=0.0,
            triggered=is_stop,
            activation=activation,
            turn_votes=turn_votes,
            speed_votes=speed_votes,
        )


class MoveToHeadingBehaviour:

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg

    def evaluate(self, state: SensorState, target_heading: float,
                 driving: bool) -> BehaviourOutput:
        err = wrap_angle(target_heading - state.yaw)
        omega = max(-self.cfg.omega_max, min(self.cfg.omega_max, self.cfg.kp_heading * err))
        v = self.cfg.v_nominal if driving else 0.0

        if driving:
            err_norm = min(1.0, abs(err) / self.cfg.head_err_sat_rad)
            activation = self.cfg.head_act_base + (
                self.cfg.head_act_max - self.cfg.head_act_base
            ) * err_norm
        else:
            activation = self.cfg.head_act_align

        turn_votes = gaussian_vote(TURN_COMMANDS, omega, self.cfg.sigma_vote_head, scale=1.0)
        speed_votes = gaussian_vote(SPEED_COMMANDS, v, self.cfg.sigma_vote_speed, scale=1.0)

        return BehaviourOutput(
            name='move_to_heading',
            v=v,
            omega=omega,
            triggered=True,
            activation=activation,
            turn_votes=turn_votes,
            speed_votes=speed_votes,
        )


class AvoidObstacleBehaviour:

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg
        self.latched_dir = 0    
        self.clear_ticks = 0    

    def reset(self) -> None:
        self.latched_dir = 0
        self.clear_ticks = 0

    def evaluate(self, state: SensorState, driving: bool) -> BehaviourOutput:
        if not driving:
            self.reset()
            zero_turn = {w: 0.0 for w in TURN_COMMANDS}
            zero_speed = {v: 0.0 for v in SPEED_COMMANDS}
            return BehaviourOutput(
                name='avoid_obstacle',
                v=0.0,
                omega=0.0,
                triggered=False,
                activation=0.0,
                turn_votes=zero_turn,
                speed_votes=zero_speed,
            )

        d_l = state.sonar_left
        d_f = state.sonar_front
        d_r = state.sonar_right
        d_min = min(d_l, d_f, d_r)

        if d_min < self.cfg.d_detect:
            u_obs = max(0.0, min(1.0, (self.cfg.d_detect - d_min) /
                                 (self.cfg.d_detect - self.cfg.d_crit)))

            if self.latched_dir == 0:
                if d_l < d_r:
                    self.latched_dir = -1   
                elif d_r < d_l:
                    self.latched_dir = 1    
                else:
                    self.latched_dir = -1  

            self.clear_ticks = self.cfg.clear_hold_ticks
            omega = self.latched_dir * (
                self.cfg.omega_avoid_min +
                (self.cfg.omega_max - self.cfg.omega_avoid_min) * u_obs
            )
            if d_min <= self.cfg.d_emergency_stop:
                v = 0.0
            else:
                v = self.cfg.v_nominal * (1.0 - self.cfg.avoid_speed_reduction * u_obs)

            triggered = True
            activation = min(0.95, 0.30 + 0.65 * u_obs)
            vote_strength = 0.45 + 0.55 * u_obs
            turn_votes = gaussian_vote(TURN_COMMANDS, omega, self.cfg.sigma_vote_avoid,
                                       scale=vote_strength)
            speed_votes = gaussian_vote(SPEED_COMMANDS, v, self.cfg.sigma_vote_speed,
                                        scale=vote_strength)

        elif self.clear_ticks > 0:
            frac = self.clear_ticks / float(self.cfg.clear_hold_ticks)
            self.clear_ticks -= 1
            if self.clear_ticks == 0:
                self.latched_dir = 0

            v = self.cfg.v_nominal
            omega = 0.0
            triggered = True
            activation = 0.45 * frac
            vote_strength = 0.60 * frac
            turn_votes = gaussian_vote(TURN_COMMANDS, 0.0, self.cfg.sigma_vote_avoid,
                                       scale=vote_strength)
            speed_votes = gaussian_vote(SPEED_COMMANDS, v, self.cfg.sigma_vote_speed,
                                        scale=vote_strength)

        else:
            self.latched_dir = 0
            v = self.cfg.v_nominal
            omega = 0.0
            triggered = False
            activation = 0.0
            turn_votes = {w: 0.0 for w in TURN_COMMANDS}
            speed_votes = {v_c: 0.0 for v_c in SPEED_COMMANDS}

        return BehaviourOutput(
            name='avoid_obstacle',
            v=v,
            omega=omega,
            triggered=triggered,
            activation=activation,
            turn_votes=turn_votes,
            speed_votes=speed_votes,
        )
