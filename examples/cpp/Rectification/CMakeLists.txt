project(rectification_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(rectification rectification.cpp ON OFF)
dai_set_example_test_labels(rectification ondevice rvc2_all rvc4 ci)
