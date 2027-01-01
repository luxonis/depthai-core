project(spatial_detection_network_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(spatial_detection spatial_detection.cpp ON OFF)
dai_set_example_test_labels(spatial_detection ondevice rvc2_all rvc4 ci_weekly)
