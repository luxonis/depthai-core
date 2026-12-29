project(neural_depth_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(neural_depth neural_depth.cpp ON OFF)
dai_set_example_test_labels(neural_depth ondevice rvc4)

dai_add_example(neural_depth_minimal neural_depth_minimal.cpp ON OFF)
dai_set_example_test_labels(neural_depth_minimal ondevice rvc4)

dai_add_example(neural_depth_rgbd neural_depth_rgbd.cpp ON OFF)
dai_set_example_test_labels(neural_depth_rgbd ondevice rvc4)

dai_add_example(neural_depth_align neural_depth_align.cpp ON OFF)
dai_set_example_test_labels(neural_depth_align ondevice rvc4)
