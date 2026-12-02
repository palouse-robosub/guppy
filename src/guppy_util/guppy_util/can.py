from typing import Union

def format_can_topic(identifier: str | int) -> str:
    """
    helper to format a can topic identifier in the expected format given a named id or numerical id
    i.e.
    "CurrentState" returns "/can/CurrentState"
    0x8 returns "/can/unknown/id_0x8"
    """

    if isinstance(identifier, str):
        return f"/can/{identifier}"

    if isinstance(identifier, int):
        return f"/can/unkown/id_0x{identifier:x}"

    raise TypeError(
        f"expected str or int, got {type(identifier).__name__}"
    )
