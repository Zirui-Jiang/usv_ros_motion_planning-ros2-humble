"""State of one 0332 stop. 0332 has no content to validate: any packet on that topic stops the vessel."""

from dataclasses import dataclass, field
from uuid import uuid4


@dataclass
class StopExecution:
    """One idempotent stop, kept separate from ordinary voyage completions."""

    superseded_request_ids: tuple = ()
    request_id: str = field(default_factory=lambda: 'ladds-stop-' + uuid4().hex)
    planner_session: str = ''
    task_id: int = -1
    accepted: bool = False
    stopped: bool = False
    attempts: int = 0
    state: str = 'STOP_PENDING'
