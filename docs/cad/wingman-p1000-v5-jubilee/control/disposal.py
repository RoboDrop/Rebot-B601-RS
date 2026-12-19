"""Offline disposal contract. No transport, pin control, timing, or automatic actions."""
from dataclasses import dataclass
from enum import Enum,auto

class Stage(Enum):
    DISPENSED=auto()
    HELD=auto()
    CLEAR_AT_WASTE=auto()
    EJECTING=auto()
    CHECK_TIP=auto()
    TIP_GONE=auto()
    RELEASED=auto()
    BLOCKED=auto()

@dataclass(frozen=True)
class Disposal:
    """One disposal, starting after confirmed dispensing. Half-completed state
    must not be reconstructed by creating a fresh instance after a fault."""
    tip_epoch:int
    stage:Stage=Stage.DISPENSED

    def observe(self,event,epoch,*,hold_confirmed=False):
        """Observe independent physical confirmations, never motor step counts.
        On any invalid transition invalidate the session and require inspection.
        Hold confirmation may come from a bench operator. An open-loop motor
        without a sensor cannot itself generate that confirmation.
        """
        if self.stage in (Stage.BLOCKED,Stage.RELEASED):
            raise RuntimeError('terminal state')
        allowed={
            Stage.DISPENSED:('blowout_held', Stage.HELD),
            Stage.HELD:('clear_over_waste',Stage.CLEAR_AT_WASTE),
            Stage.CLEAR_AT_WASTE:('eject_tip',Stage.EJECTING),
            Stage.EJECTING:('ejector_returned',Stage.CHECK_TIP),
            Stage.CHECK_TIP:('absence_verified',Stage.TIP_GONE),
            Stage.TIP_GONE:('release_blowout',Stage.RELEASED)
        }
        name,target=allowed[self.stage]
        if event!=name or hold_confirmed is not True or epoch!=self.tip_epoch:
            return Disposal(self.tip_epoch+1,Stage.BLOCKED)
        return Disposal(self.tip_epoch+(target==Stage.EJECTING),target)

    @property
    def permitted_action(self):
        """A state requirement only. An actual driver needs qualified feedback."""
        return {
            Stage.DISPENSED:'explicit_blowout_hold_only',
            Stage.HELD:'hold_P',
            Stage.CLEAR_AT_WASTE:'hold_P',
            Stage.EJECTING:'hold_P_press_and_return_E_only',
            Stage.CHECK_TIP:'hold_P',
            Stage.TIP_GONE:'hold_P',
            Stage.RELEASED:'explicit_P_return_authorized',
            Stage.BLOCKED:'block_return_and_replay_preserve_hold_if_available'
        }[self.stage]
