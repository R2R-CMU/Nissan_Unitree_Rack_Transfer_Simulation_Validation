from pathlib import Path
import numpy as np, onnx
from onnx import TensorProto as T, helper as h, numpy_helper as nh

w = np.load("sim_kitting/locomotion/walk_weights.npz")
init = []


def parameter(name, arr):
    init.append(nh.from_array(np.ascontiguousarray(arr, dtype=np.float32), name))
    return name


def wt(name, trans=False):
    return parameter(name.replace(".", "_"), w[name].T if trans else w[name])


nodes = []


def node(kind, inputs, outputs, **kwargs):
    if isinstance(outputs, str):
        outputs = [outputs]
    nodes.append(h.make_node(kind, inputs, outputs, **kwargs))


node("MatMul", ["obs", wt("memory.weight_ih_l0", True)], "input_gates")
node("MatMul", ["hidden", wt("memory.weight_hh_l0", True)], "hidden_gates")
node("Add", ["input_gates", "hidden_gates"], "w_gates")
node("Add", ["w_gates", wt("memory.bias_ih_l0")], "biased")
node("Add", ["biased", wt("memory.bias_hh_l0")], "gates")
node("Split", ["gates"], ["i", "f", "g", "o"], axis=1)
for name in ("i", "f", "o"):
    node("Sigmoid", [name], name + "_sig")
node("Tanh", ["g"], "g_tanh")
node("Mul", ["f_sig", "cell"], "fc")
node("Mul", ["i_sig", "g_tanh"], "ig")
node("Add", ["fc", "ig"], "new_cell")
node("Tanh", ["new_cell"], "ct")
node("Mul", ["o_sig", "ct"], "new_hidden")
node("MatMul", ["new_hidden", wt("actor.0.weight", True)], "a")
node("Add", ["a", wt("actor.0.bias")], "z")
node("Elu", ["z"], "activated")
node("MatMul", ["activated", wt("actor.2.weight", True)], "v")
node("Add", ["v", wt("actor.2.bias")], "action")


def val(key, n):
    return h.make_tensor_value_info(key, T.FLOAT, [1, n])


graph = h.make_graph(
    nodes,
    "Unitree G1 47-input 12-actuator recurrent walk",
    [val("obs", 47), val("hidden", 64), val("cell", 64)],
    [val("action", 12), val("new_hidden", 64), val("new_cell", 64)],
    init,
)
model = h.make_model(
    graph, opset_imports=[h.make_opsetid("", 17)], producer_name="Reel to Real"
)
model.ir_version = 9
onnx.checker.check_model(model)
onnx.save(model, "unitree_g1_walk.onnx")
