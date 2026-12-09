"""Encoding of recorded call arguments, so a graph can travel as JSON and be replayed elsewhere."""

import base64
import importlib
import pickle


def _resolve(module, qualname):
    obj = importlib.import_module(module)
    for part in qualname.split("."):
        obj = getattr(obj, part)
    return obj


def classDesc(cls):
    return [cls.__module__, cls.__qualname__]


def resolveClass(desc):
    module, qualname = desc
    if module == "__main__":
        import __main__

        if not hasattr(__main__, qualname.split(".")[0]):
            raise RuntimeError(
                "dai2dai: class %s is defined in the main script, which this device does not run. "
                "Move it to a module in the app folder (for example nodes.py)." % qualname
            )
    return _resolve(module, qualname)


def encode(value, refOf):
    ref = refOf(value)
    if ref is not None:
        return {"$r": ref}
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (bytes, bytearray)):
        return {"$b": base64.b64encode(bytes(value)).decode()}
    if isinstance(value, tuple):
        return {"$t": [encode(v, refOf) for v in value]}
    if isinstance(value, list):
        return [encode(v, refOf) for v in value]
    if isinstance(value, dict):
        return {"$d": [[encode(k, refOf), encode(v, refOf)] for k, v in value.items()]}
    if isinstance(value, type):
        return {"$c": classDesc(value)}
    kind = type(value)
    if hasattr(kind, "__members__") and hasattr(value, "name"):
        return {"$e": [kind.__module__, kind.__qualname__, value.name]}
    return {"$p": base64.b64encode(pickle.dumps(value)).decode()}


def decode(value, resolveRef):
    if isinstance(value, list):
        return [decode(v, resolveRef) for v in value]
    if not isinstance(value, dict):
        return value
    if "$r" in value:
        return resolveRef(value["$r"])
    if "$b" in value:
        return base64.b64decode(value["$b"])
    if "$t" in value:
        return tuple(decode(v, resolveRef) for v in value["$t"])
    if "$d" in value:
        return {decode(k, resolveRef): decode(v, resolveRef) for k, v in value["$d"]}
    if "$c" in value:
        return resolveClass(value["$c"])
    if "$e" in value:
        module, qualname, name = value["$e"]
        return getattr(_resolve(module, qualname), name)
    if "$p" in value:
        return pickle.loads(base64.b64decode(value["$p"]))
    raise ValueError("dai2dai: cannot decode %r" % (value,))


def refsIn(value):
    if isinstance(value, list):
        for v in value:
            yield from refsIn(v)
    elif isinstance(value, dict):
        if "$r" in value:
            yield value["$r"]
        elif "$t" in value:
            yield from refsIn(value["$t"])
        elif "$d" in value:
            for k, v in value["$d"]:
                yield from refsIn(k)
                yield from refsIn(v)
