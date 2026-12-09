"""The recorded pipeline graph: an ordered list of operations that every participant can replay.

References ("rids") name objects created while recording:
  ["n", i]            node i
  ["o", k]            result of call operation k (for example an Output from requestOutput)
  ["a", rid, "name"]  attribute of another reference (for example node.out)
  ["q", k]            the host side of input queue operation k
"""

import hashlib
import json

MASTER = "@master"


def ridKey(rid):
    return json.dumps(rid, separators=(",", ":"))


def streamKey(rid, consumer):
    return "%s>%s" % (ridKey(rid), consumer)


class Graph:
    def __init__(self):
        self.ops = []
        self.nodeOwner = {}

    @classmethod
    def fromOps(cls, ops):
        graph = cls()
        graph.ops = ops
        for op in ops:
            if op["k"] == "create":
                graph.nodeOwner[op["node"]] = op["owner"]
        return graph

    def add(self, op):
        op["id"] = len(self.ops)
        self.ops.append(op)
        return op["id"]

    def owner(self, rid):
        kind = rid[0]
        if kind == "n":
            return self.nodeOwner[rid[1]]
        if kind == "o":
            return self.ops[rid[1]]["owner"]
        if kind == "a":
            return self.owner(rid[1])
        raise ValueError("dai2dai: no owner for %r" % (rid,))

    def owners(self):
        return set(self.nodeOwner.values())

    def nodeCount(self, owner):
        return sum(1 for o in self.nodeOwner.values() if o == owner)

    def hash(self):
        data = json.dumps(self.ops, sort_keys=True, separators=(",", ":")).encode()
        return hashlib.sha256(data).hexdigest()[:16]
