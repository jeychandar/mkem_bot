from typing import Tuple

from .behaviours import (
    BehaviourOutput,
    ControllerConfig,
    SPEED_COMMANDS,
    TURN_COMMANDS,
)


class PriorityCoordinator:

    name = 'priority'

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg

    def arbitrate(
        self,
        b_stop: BehaviourOutput,
        b_avoid: BehaviourOutput,
        b_head: BehaviourOutput,
    ) -> Tuple[float, float, str]:
        if b_stop.triggered:
            return b_stop.v, b_stop.omega, b_stop.name
        if b_avoid.triggered:
            return b_avoid.v, b_avoid.omega, b_avoid.name
        return b_head.v, b_head.omega, b_head.name


class ActionSelectionCoordinator:

    name = 'action_selection'

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg

    def arbitrate(
        self,
        b_stop: BehaviourOutput,
        b_avoid: BehaviourOutput,
        b_head: BehaviourOutput,
    ) -> Tuple[float, float, str]:
        winner = max((b_stop, b_avoid, b_head), key=lambda b: b.activation)
        return winner.v, winner.omega, winner.name


class VotingDAMNCoordinator:

    name = 'voting'

    def __init__(self, cfg: ControllerConfig):
        self.cfg = cfg

    def arbitrate(
        self,
        b_stop: BehaviourOutput,
        b_avoid: BehaviourOutput,
        b_head: BehaviourOutput,
    ) -> Tuple[float, float, str]:
      
        best_omega = 0.0
        best_turn_score = -float('inf')
        for w in TURN_COMMANDS:
            score = (
                self.cfg.w_turn_stop * b_stop.turn_votes[w]
                + self.cfg.w_turn_avoid * b_avoid.turn_votes[w]
                + self.cfg.w_turn_head * b_head.turn_votes[w]
            )
            if score > best_turn_score:
                best_turn_score = score
                best_omega = w

   
        best_v = 0.0
        best_speed_score = -float('inf')
        for v in SPEED_COMMANDS:
            score = (
                self.cfg.w_speed_stop * b_stop.speed_votes[v]
                + self.cfg.w_speed_avoid * b_avoid.speed_votes[v]
                + self.cfg.w_speed_head * b_head.speed_votes[v]
            )
            if score > best_speed_score:
                best_speed_score = score
                best_v = v

        return best_v, best_omega, 'damn_vote'


COORDINATORS = {
    'priority': PriorityCoordinator,
    'action_selection': ActionSelectionCoordinator,
    'voting': VotingDAMNCoordinator,
}
