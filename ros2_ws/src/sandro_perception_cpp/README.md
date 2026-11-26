# sandro_perception_cpp

`sandro_perception`'s `height_profile` node in C++: the same node name,
parameters, topics and messages, the one the launches start (`perception:=python` for the original). What is
ported, how it is held against the Python original and what it costs:
`../sandro_perception/README.md`, "The C++ node".

- `include/`, `src/height_profile.cpp`, `src/follower.cpp`: the estimator, no ROS
  (`sandro_perception/height_profile.py` and `follow.py`, line by line).
- `src/height_profile_node.cpp`, `src/main.cpp`: the node (`node.py`), as the
  component `sandro_perception::HeightProfileNode` and the executable
  `height_profile`.
- `src/replay.cpp`: the estimator fed from a trace file; `test/perception_trace.py`
  writes the traces from sandro_perception's rendered-depth harness.
- `test/test_parity.py`: both implementations on the same inputs;
  `test/test_core.cpp`: the estimator alone.
- `tools/benchmark.py`: per-call times of the two cores on one trace.
