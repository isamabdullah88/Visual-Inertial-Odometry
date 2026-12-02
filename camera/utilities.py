import logging
from .camera_state import CameraState

logger = logging.getLogger(name=__name__)
def id2state(id: int, states: list[CameraState]) -> CameraState:
    for i, state in enumerate(states):
        if state.id == id:
            return state
        
    logger.error(f"Camera state with id {id} not found.")
    raise ValueError(f"Camera state with id {id} not found.")