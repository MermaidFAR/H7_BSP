#!/usr/bin/env python3
"""Export one policy to a C++ header for alg_policy.h (C++14 or later).

  python3 tools/export_policy_weights.py model.json -o weights.h --name Actor

MLP JSON example (each weight matrix is [out][in], default activation linear):
  {"layers":[{"weight":[[1,2]],"bias":[0],"activation":"tanh"}],
   "obs_norm":{"mean":[0,0],"inv_std":[1,1],"clip_limit":5},
   "action_map":{"scale":[2],"offset":[0],"lower":[-1],"upper":[1]}}
Optional layer key elu_alpha defaults to 1. Bias and both maps are optional.
NPZ (NumPy) and flat JSON use dotted keys, e.g. layers.0.weight, layers.0.bias,
layers.0.activation (scalar string), obs_norm.mean, action_map.scale.
For GRUCell use PyTorch keys weight_ih, weight_hh, bias_ih, bias_hh (r,z,n).
ONNX (onnx package) accepts sequential Gemm/MatMul, optional Add bias and
Relu/Elu/Tanh, or one forward GRU with linear_before_reset=1 (weights only).
"""

import argparse
import json
import math
from pathlib import Path
import re
import struct


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    require(type(value) in (int, float), "expected a number")
    result = struct.unpack("f", struct.pack("f", value))[0]
    require(math.isfinite(result), "expected finite float32")
    return result


def literal(value):
    text = format(number(value), ".9g")
    if "." not in text and "e" not in text:
        text += ".0"
    return text + "f"


def matrix(rows):
    require(isinstance(rows, list) and 0 < len(rows) <= 65535, "invalid row count")
    require(isinstance(rows[0], list) and 0 < len(rows[0]) <= 65535, "invalid column count")
    width = len(rows[0])
    require(all(isinstance(row, list) and len(row) == width for row in rows), "ragged matrix")
    return len(rows), width, [x for row in rows for x in row]


def flatten(data):
    require(isinstance(data, dict), "expected a weight dictionary")
    flat = {}

    def add(key, value):
        require(key not in flat, f"duplicate field {key}")
        flat[key] = value

    for key, value in data.items():
        if key == "layers":
            require(isinstance(value, list), "expected layers array")
            for i, layer in enumerate(value):
                for field, item in layer.items():
                    add(f"layers.{i}.{field}", item)
        elif isinstance(value, dict):
            for field, item in value.items():
                add(f"{key}.{field}", item)
        else:
            add(key, value)
    return flat


def export(data, name):
    require(re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name) and "__" not in name
            and not name.endswith("_"), "invalid symbol prefix")
    fields = flatten(data)
    lines = ['#pragma once', '', '#include "alg_policy.h"', '']

    def array(key, count, values=None):
        if values is None:
            values = fields.pop(key, None)
        if values is None:
            return "nullptr"
        require(isinstance(values, list) and len(values) == count, f"{key}: expected {count} values")
        symbol = name + "_" + key.replace(".", "_")
        lines.append(f"static const float {symbol}[] = {{")
        for i in range(0, count, 8):
            lines.append("    " + ", ".join(literal(v) for v in values[i:i + 8]) + ",")
        lines.extend(["};", ""])
        return symbol

    if "weight_ih" in fields:
        rows, inputs, wi = matrix(fields.pop("weight_ih"))
        hh_rows, hidden, wh = matrix(fields.pop("weight_hh"))
        require(rows == hh_rows == 3 * hidden, "expected GRU weights [3H,I] and [3H,H]")
        params = [array("weight_ih", rows * inputs, wi), array("weight_hh", rows * hidden, wh),
                  array("bias_ih", rows), array("bias_hh", rows), str(inputs), str(hidden)]
        lines.append(f"static const Struct_Policy_GRU_Config {name}_Config = {{")
        lines.append("    " + ", ".join(params) + "};")
    else:
        layers = []
        inputs = outputs = 0
        while f"layers.{len(layers)}.weight" in fields:
            key = f"layers.{len(layers)}."
            height, width, weights = matrix(fields.pop(key + "weight"))
            require(not layers or outputs == width, "disconnected layers")
            inputs = inputs or width
            outputs = height
            activation = fields.pop(key + "activation", "linear").upper()
            require(activation in ("LINEAR", "RELU", "ELU", "TANH", "SWISH"), "invalid activation")
            alpha = number(fields.pop(key + "elu_alpha", 1))
            require(activation != "ELU" or alpha > 0, "expected positive ELU alpha")
            w = array(key + "weight", width * height, weights)
            b = array(key + "bias", height)
            layers.append(f"    {{{w}, {b}, {width}, {height}, POLICY_ACT_{activation}, {literal(alpha)}}},")
        require(1 <= len(layers) <= 255, "expected 1 to 255 layers numbered from zero")
        mean = array("obs_norm.mean", inputs)
        inv = array("obs_norm.inv_std", inputs)
        require((mean == "nullptr") == (inv == "nullptr"), "provide both mean and inv_std")
        clip = literal(fields.pop("obs_norm.clip_limit", 0))
        lower, upper = fields.get("action_map.lower"), fields.get("action_map.upper")
        action = [array("action_map." + key, outputs) for key in ("scale", "offset", "lower", "upper")]
        if lower is not None and upper is not None:
            require(all(number(a) <= number(b) for a, b in zip(lower, upper)), "inverted action limits")
        lines.extend([f"static const Struct_Policy_Layer_Desc {name}_Layers[] = {{", *layers, "};", "",
                      f"static const Struct_Policy_MLP_Config {name}_Config = {{",
                      f"    {name}_Layers, {len(layers)}, {{{mean}, {inv}, {clip}}},",
                      "    {" + ", ".join(action) + "}};"])
    require(not fields, "unknown fields: " + ", ".join(fields))
    return "\n".join(lines) + "\n"


def load_onnx(path):
    import onnx
    from onnx import helper, numpy_helper

    model = onnx.load(str(path), load_external_data=False)
    onnx.checker.check_model(model)
    graph = model.graph
    tensors = {w.name: numpy_helper.to_array(w) for w in graph.initializer}
    require(all(node.domain in ("", "ai.onnx") for node in graph.node), "custom ONNX operator")

    def attributes(node):
        return {a.name: helper.get_attribute_value(a) for a in node.attribute}

    if len(graph.node) == 1 and graph.node[0].op_type == "GRU":
        node = graph.node[0]
        attrs = attributes(node)
        require(attrs.get("linear_before_reset") == 1 and attrs.get("direction", b"forward") == b"forward"
                and attrs.get("activations", [b"Sigmoid", b"Tanh"]) == [b"Sigmoid", b"Tanh"]
                and "clip" not in attrs, "incompatible ONNX GRU")
        h = attrs["hidden_size"]

        def reorder(values):
            # ONNX z,r,h -> PyTorch r,z,n
            require(len(values) == 3 * h, "GRU gate size mismatch")
            return values[h:2*h] + values[:h] + values[2*h:]

        result = {"weight_ih": reorder(tensors[node.input[1]][0].tolist()),
                  "weight_hh": reorder(tensors[node.input[2]][0].tolist())}
        if len(node.input) > 3 and node.input[3]:
            biases = tensors[node.input[3]][0].tolist()
            result["bias_ih"] = reorder(biases[:3*h])
            result["bias_hh"] = reorder(biases[3*h:])
        return result

    inputs = [v.name for v in graph.input if v.name not in tensors]
    require(len(inputs) == len(graph.output) == 1, "expected single-input single-output MLP")
    current = inputs[0]
    layers = []
    for node in graph.node:
        op, args, attrs = node.op_type, node.input, attributes(node)
        require(args[0] == current and len(node.output) == 1, "expected sequential ONNX graph")
        current = node.output[0]
        if op in ("Gemm", "MatMul"):
            require(not attrs.get("transA") and attrs.get("alpha", 1) == attrs.get("beta", 1) == 1,
                    "unsupported Gemm scaling or transA")
            w = tensors[args[1]]
            require(w.ndim == 2, "expected matrix weights")
            layers.append({"weight": (w if attrs.get("transB") else w.T).tolist()})
            if len(args) < 3 or not args[2]:
                continue
        elif op in ("Relu", "Elu", "Tanh") and layers and "activation" not in layers[-1]:
            layers[-1].update(activation=op, elu_alpha=attrs.get("alpha", 1))
            continue
        elif op != "Add" or not layers or "activation" in layers[-1] or "bias" in layers[-1]:
            raise ValueError(f"unsupported ONNX operation or order: {op}")
        bias = tensors[args[-1]]
        require(bias.ndim == 1 or (bias.ndim == 2 and bias.shape[0] == 1), "expected row bias")
        layers[-1]["bias"] = bias.reshape(-1).tolist()
    require(current == graph.output[0].name, "unexpected graph output")
    return {"layers": layers}


def load(path):
    suffix = path.suffix.lower()
    if suffix == ".json":
        return json.loads(path.read_text(encoding="utf-8"))
    if suffix == ".npz":
        import numpy as np
        with np.load(path, allow_pickle=False) as data:
            return {k: data[k].tolist() for k in data.files}
    if suffix == ".onnx":
        return load_onnx(path)
    raise ValueError("expected .json, .npz or .onnx")


def self_test():
    model = {"layers": [{"weight": [[1, -2]], "activation": "swish"}],
             "action_map": {"scale": [0.5]}}
    header = export(model, "Actor")
    require("1.0f, -2.0f," in header and "nullptr, 2, 1, POLICY_ACT_SWISH, 1.0f" in header
            and "Struct_Policy_MLP_Config Actor_Config" in header and "0.5f," in header, "MLP format")
    cell = {"weight_ih": [[1, 0]] * 3, "weight_hh": [[1]] * 3}
    header = export(cell, "Cell")
    require("Struct_Policy_GRU_Config Cell_Config" in header
            and "Cell_weight_ih, Cell_weight_hh, nullptr, nullptr, 2, 1};" in header, "GRU format")
    for invalid in ({"layers.0.weight": [[math.nan]]}, {"layers.0.weight": [[0], [1, 2]]},
                    dict(cell, bias_ih=[1]), dict(model, obs_norm={"mean": [0, 0]})):
        try:
            export(invalid, "Test")
        except ValueError:
            continue
        raise ValueError("invalid model accepted")
    print("Policy export self-test passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=Path, nargs="?")
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument("--name", default="Policy")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.input or not args.output:
        parser.error("provide input and -o output.h")
    try:
        require(args.input.resolve() != args.output.resolve(), "output would overwrite input")
        header = export(load(args.input), args.name)
        args.output.write_text(header, encoding="utf-8")
    except (ImportError, OSError, ValueError, TypeError, AttributeError, LookupError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
