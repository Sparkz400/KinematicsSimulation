"""The simulator from Python: the native module (crates/sim-py/src/lib.rs, re-exported here) and, with the extra `mcp`,
an MCP server for LLM clients (`kinematics_sim.mcp`, docs/mcp.md)."""

import functools as _functools
import types as _types

from . import kinematics_sim as _native
from .kinematics_sim import *  # noqa: F403
from .kinematics_sim import __all__ as _names
from .kinematics_sim import __version__  # noqa: F401


class Result(dict):
    """The dict a function returned for a config, with `made_with`: what it was calculated with (`Config.made_with`)."""

    made_with: dict


def _traced(function):
    @_functools.wraps(function)
    def call(*args, **kwargs):
        out = function(*args, **kwargs)
        config = args[0] if args else kwargs.get("config")
        if type(out) is dict and isinstance(config, _native.Config):
            out = Result(out)
            out.made_with = config.made_with()
        return out

    return call


for _name in _names:
    if isinstance(getattr(_native, _name), _types.BuiltinFunctionType):
        globals()[_name] = _traced(getattr(_native, _name))

__all__ = [*_names, "Result"]
