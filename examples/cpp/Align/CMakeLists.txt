project(align_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(img_detections_align img_detections_align.cpp ON OFF)
dai_set_example_test_labels(img_detections_align ondevice rvc4 ci_weekly)

dai_add_example(custom_message_align custom_message_align.cpp ON OFF)
dai_set_example_test_labels(custom_message_align ondevice rvc2_all rvc4 ci_weekly)

dai_add_example(depth_image_align depth_image_align.cpp ON OFF)
dai_set_example_test_labels(depth_image_align ondevice rvc2_all rvc4 ci_weekly)
