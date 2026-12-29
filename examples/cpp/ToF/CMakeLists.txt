project(tof_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(tof_minimal tof_minimal.cpp OFF OFF)
dai_add_example(tof_all_queues tof_all_queues.cpp OFF OFF)
dai_add_example(tof_align tof_align.cpp OFF OFF)
