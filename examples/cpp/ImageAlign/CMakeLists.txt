project(depth_align_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(depth_align depth_align.cpp ON OFF)
dai_set_example_test_labels(depth_align ondevice rvc2_all rvc4 ci_weekly)