#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { DAI_ELEM_U8 = 0, DAI_ELEM_S8 = 1, DAI_ELEM_U16 = 2, DAI_ELEM_S16 = 3, DAI_ELEM_F16 = 4, DAI_ELEM_S32 = 5, DAI_ELEM_F32 = 6, DAI_ELEM_F64 = 7 };
enum { DAI_ERROR_NULL = -1, DAI_ERROR_SIZE = -2, DAI_ERROR_TYPE = -3, DAI_ERROR_STRIDE = -4, DAI_ERROR_OVERLAP = -5, DAI_ERROR_ARG = -6, DAI_ERROR_PANIC = -7, DAI_ERROR_GPU = -8 };

typedef struct DaiImage {
    uint8_t* data;
    int64_t stride;
    int32_t width;
    int32_t height;
    uint8_t elem;
    uint8_t channels;
    uint8_t reserved[6];
} DaiImage;

typedef void (*DaiTask)(void* context, int32_t index);

int32_t dai_imgproc_set_simd_cap(int32_t cap, int32_t* level);
int32_t dai_imgproc_mat3_mul(const double* a, const double* b, double* out);
int32_t dai_imgproc_mat3_invert(const double* m, double* out, int32_t* invertible);
int32_t dai_imgproc_parallel_for(int32_t count, double work_ns, int32_t max_threads, DaiTask task, void* context);

int32_t dai_arith_compare(const DaiImage* src_img, const DaiImage* dst_img, int32_t op, double value);
int32_t dai_arith_neural_mask(const DaiImage* disp, const DaiImage* conf, const DaiImage* edge, float t_conf, float t_edge);
int32_t dai_arith_neural_outputs(const DaiImage* disp, const DaiImage* conf, const DaiImage* edge, const DaiImage* disp16, const DaiImage* conf8, const DaiImage* edge8, float t_conf, float t_edge, int32_t mask);
int32_t dai_arith_copy_make_border(const DaiImage* src_img, const DaiImage* dst_img, int32_t top, int32_t left, int32_t border);
int32_t dai_arith_bitwise(const DaiImage* a, const DaiImage* b, const DaiImage* dst_img, int32_t op);
int32_t dai_arith_set(const DaiImage* dst_img, const double* value, const DaiImage* mask);
int32_t dai_arith_copy_masked(const DaiImage* src_img, const DaiImage* dst_img, const DaiImage* mask);
int32_t dai_arith_count_nonzero(const DaiImage* src_img, uint64_t* count);
int32_t dai_arith_reduce_max_rows(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_arith_patch_nans(const DaiImage* img, double value);
int32_t dai_arith_f32(const DaiImage* a, const DaiImage* b, const DaiImage* dst_img, int32_t op);
int32_t dai_arith_f32_scalar(const DaiImage* img, int32_t op, double value);
int32_t dai_arith_gain_u8(const DaiImage* img, const double* gain);
int32_t dai_arith_accumulate_product(const DaiImage* a, const DaiImage* b, const DaiImage* dst_img);

int32_t dai_calib_solve_svd(const double* a, uint32_t a_len, const double* b, uint32_t rows, double* x, uint32_t cols);
int32_t dai_calib_svd_solve_z(const double* a, uint32_t rows, double* x);
int32_t dai_calib_get_perspective_transform(const float* src_pts, const float* dst_pts, double* out);
int32_t dai_calib_perspective_transform(const DaiImage* src_pts, const DaiImage* dst_pts, const double* m);
int32_t dai_calib_rodrigues_to_matrix(const double* rvec, double* out);
int32_t dai_calib_rodrigues_to_vector(const double* m, double* out);
int32_t dai_calib_stereo_rectify(const double* k1, const double* d1, int32_t n_d1, const double* k2, const double* d2, int32_t n_d2, int32_t width, int32_t height, const double* rotation, const double* translation, double alpha, int32_t new_width, int32_t new_height, double* r1, double* r2, double* p1, double* p2);
int32_t dai_calib_get_optimal_new_camera_matrix(const double* camera, const double* dist, int32_t n_dist, int32_t width, int32_t height, double alpha, double* out_m);
int32_t dai_calib_init_undistort_rectify_map(const double* camera, const double* dist, int32_t n_dist, const double* rotation, const double* new_camera, const DaiImage* map_x, const DaiImage* map_y, const DaiImage* fixed_xy, const DaiImage* fixed_frac);
int32_t dai_calib_undistort_points(const DaiImage* src_pts, const DaiImage* dst_pts, const double* camera, const double* dist, int32_t n_dist, int32_t max_count);
int32_t dai_calib_fisheye_undistort_points(const DaiImage* src_pts, const DaiImage* dst_pts, const double* camera, const double* dist);

int32_t dai_color_move(const DaiImage* src_imgs, int32_t n_src, const DaiImage* dst_imgs, int32_t n_dst, const int32_t* map);
int32_t dai_color_bgr_to_gray(const DaiImage* src_imgs, int32_t n_src, const DaiImage* dst_img, int32_t flags);
int32_t dai_color_bgr_to_yuv420(const DaiImage* src_imgs, int32_t n_src, const DaiImage* y, const DaiImage* c0, const DaiImage* c1, int32_t flags);
int32_t dai_color_bgr_to_yuyv(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_color_yuv420_to_bgr(const DaiImage* y, const DaiImage* c0, const DaiImage* c1, const DaiImage* dst_imgs, int32_t n_dst, int32_t flags);
int32_t dai_color_yuyv_to_bgr(const DaiImage* src_img, const DaiImage* dst_imgs, int32_t n_dst, int32_t flags);

int32_t dai_contour_min_area_rect(const DaiImage* points, float* out);
int32_t dai_contour_box_points(const float* rect, float* out);
int32_t dai_contour_fill_poly(const DaiImage* img, const DaiImage* points, uint8_t value);
int32_t dai_contour_find(const DaiImage* img, const DaiImage* scratch, int32_t mode, int32_t value, const DaiImage* points, const DaiImage* sizes, int32_t* counts);
int32_t dai_contour_area(const DaiImage* contour, double* area);
int32_t dai_contour_bounding_rect(const DaiImage* points, int32_t* rect);
int32_t dai_contour_put_text(const DaiImage* img, const uint8_t* text, int32_t len, int32_t x, int32_t y, const double* color);

int32_t dai_convert_scale(const DaiImage* src_img, const DaiImage* dst_img, double alpha, double beta, int32_t reverse);

int32_t dai_depth_decimate(const DaiImage* src_img, const DaiImage* dst_img, int32_t factor, int32_t mode);
int32_t dai_depth_disparity_table(float fixed_numerator, int32_t scale_factor, uint16_t* table);
int32_t dai_depth_disparity_to_depth_u16(const DaiImage* disparity, const DaiImage* depth, const uint16_t* table);
int32_t dai_depth_disparity_to_depth_f32(const DaiImage* disparity, const DaiImage* depth, float multiplier);
int32_t dai_depth_scale(const DaiImage* img, int32_t factor);
int32_t dai_depth_combine_levels(const DaiImage* img, const DaiImage* low, int32_t num_disparities);
int32_t dai_depth_range_mask(const DaiImage* img, int32_t min, int32_t max);
int32_t dai_depth_brightness_mask(const DaiImage* reference, const DaiImage* disparity, int32_t min, int32_t max);
int32_t dai_depth_left_right_check(const DaiImage* disparity, const DaiImage* secondary, uint32_t threshold, int32_t right_to_left);
int32_t dai_depth_spatial_filter(const DaiImage* img, float alpha, int32_t delta, int32_t iterations, int32_t hole_radius);
int32_t dai_depth_temporal_filter(const DaiImage* frame, const DaiImage* acc, const DaiImage* history, float alpha, int32_t delta, int32_t mode, int32_t frame_index);
int32_t dai_depth_transpose_half_table(const DaiImage* src_img, const DaiImage* dst_img, const uint8_t* table);

int32_t dai_estimate_match_pairs(int32_t n_pairs, const int32_t* offsets, const float* pts1, const float* pts2, const int32_t* sizes, uint8_t* mask, double* h, uint8_t* has_h, int32_t* num_inliers, double* confidence);
int32_t dai_estimate_component(int32_t n, const double* confidence, float threshold, int32_t* indices, int32_t* kept);
int32_t dai_estimate_cameras(int32_t n, const int32_t* sizes, const int32_t* kp_offsets, const float* kp, const double* h, const uint8_t* has_h, const int32_t* num_inliers, const double* confidence, const int32_t* m_offsets, const int32_t* matches, const uint8_t* mask, int32_t n_edges, const int32_t* edges, double conf_thresh, int32_t wave, double* cams, int32_t* status);

int32_t dai_features_dot_match(const double* reference, uint32_t reference_count, const double* target, uint32_t target_count, uint32_t size, uint32_t* best_target, double* best_value, uint32_t* best_reference);
int32_t dai_features_fast(const DaiImage* img, int32_t threshold, int32_t border, int32_t* xs, int32_t* ys, int32_t* scores, uint32_t capacity, uint32_t* count);
int32_t dai_features_match(const DaiImage* desc1, const DaiImage* desc2, float match_conf, uint64_t* rng_state, int32_t* queries, int32_t* trains, uint32_t capacity, uint32_t* count);
int32_t dai_features_orb_level_features(int32_t nfeatures, int32_t* out);
int32_t dai_features_orb_harris(const DaiImage* layer, const float* xs, const float* ys, uint32_t n, float* responses);
int32_t dai_features_orb_angles(const DaiImage* layer, const float* xs, const float* ys, uint32_t n, float* angles);
int32_t dai_features_orb_descriptors(const DaiImage* blurred, const float* xs, const float* ys, const float* angles, uint32_t n, uint8_t* desc);

int32_t dai_filter_box_f32(const DaiImage* img, int32_t ksize);
int32_t dai_filter_gaussian_u8(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_filter_gaussian_row_f64(const DaiImage* src_img, const DaiImage* dst_img, double sigma);
int32_t dai_filter_smooth121_f32(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_filter_median(const DaiImage* src_img, const DaiImage* dst_img, int32_t ksize);
int32_t dai_filter_morph(const DaiImage* src_img, const DaiImage* dst_img, int32_t op, int32_t shape, int32_t iterations);
int32_t dai_filter_pyr_down(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_filter_pyr_up(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_filter_sobel_magnitude(const DaiImage* src_img, const DaiImage* dst_img, int32_t ksize);

int32_t dai_gpu_depth_chain(const int32_t* params, uint32_t params_len, const DaiImage* images, const uint64_t* bufs, const uint16_t* table, uint64_t table_buf);
int32_t dai_gpu_median(const DaiImage* src_img, uint64_t src_buf, const DaiImage* dst_img, uint64_t dst_buf, int32_t ksize);
int32_t dai_gpu_available(int32_t* available);
int32_t dai_gpu_warmup_planes(int32_t* ready);
int32_t dai_gpu_import(int32_t fd, uint8_t* host, uint64_t bytes, int32_t copy, uint64_t* handle);
int32_t dai_gpu_release(uint64_t handle);
int32_t dai_gpu_planes(int32_t count, const int32_t* kinds, const DaiImage* srcs, const uint64_t* src_bufs, const DaiImage* dsts, const uint64_t* dst_bufs, const DaiImage* maps, const uint64_t* map_bufs, const uint64_t* aux, const uint32_t* aux_lens, const uint64_t* aux_bufs, const double* values);
int32_t dai_gpu_affine_tables(const double* m, int32_t dst_w, int32_t dst_h, int32_t* out);
int32_t dai_gpu_vpp_mask(const DaiImage* img, uint64_t img_buf, const DaiImage* conf, uint64_t conf_buf, const DaiImage* mask_img, uint64_t mask_buf, int32_t ksize, double texture_thr, double confidence_thr, int32_t morph_iterations);

int32_t dai_lut_colorize_depth(const DaiImage* src_img, const DaiImage* dst_img, float min, float max, int32_t map, int32_t use_log, uint64_t* state);
uint32_t dai_lut_colorize_state_bytes(void);
int32_t dai_lut_u8(const DaiImage* src_img, const DaiImage* dst_img, const uint8_t* table, uint32_t table_len);
int32_t dai_lut_colormap(int32_t map, int32_t rgb, uint8_t* out);

int32_t dai_points_remap(const DaiImage* src_pts, const DaiImage* dst_pts, const float* params, int32_t from_model, int32_t to_model, int32_t flags, uint64_t* first_bad);
int32_t dai_points_cloud(const DaiImage* depth, const DaiImage* rays, const DaiImage* color, const float* transform, float scale, uint32_t min_depth, uint32_t max_depth, int32_t organized, int32_t rays_repeat, float* points, uint64_t* count);
int32_t dai_points_bounds(const uint8_t* points, uint64_t bytes, int32_t point_bytes, float* bounds);

int32_t dai_region_components8(const DaiImage* src_img, const DaiImage* labels_img, int32_t* stats, int32_t capacity, int32_t* count);
int32_t dai_region_distance_l1(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_region_distance_l2_precise(const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_region_flood_fill4(const DaiImage* img, int32_t x, int32_t y, uint8_t new_val);
int32_t dai_region_bounding_rect(const DaiImage* mask, int32_t* rect);
int32_t dai_region_speckle_work_bytes(int32_t width, int32_t height, uint64_t* bytes);
int32_t dai_region_filter_speckles(const DaiImage* img, int32_t max_size, int32_t max_diff, uint8_t* work, uint64_t work_bytes);

int32_t dai_remap_cubic(const DaiImage* src_img, const DaiImage* dst_img, const DaiImage* xy, const DaiImage* frac, const double* value);
int32_t dai_remap_gather(const DaiImage* offsets, int32_t pitch, int32_t channels, const DaiImage* srcs, const DaiImage* dsts, int32_t count, const double* values);
int32_t dai_remap_linear(const DaiImage* src_img, const DaiImage* dst_img, const DaiImage* xy, const DaiImage* frac, int32_t border, const double* value);
int32_t dai_remap_fixed_map(const DaiImage* map_x, const DaiImage* map_y, const DaiImage* xy, const DaiImage* frac);
int32_t dai_remap_gather_map(const DaiImage* map_x, const DaiImage* map_y, int32_t src_width, int32_t src_height, int32_t pitch, int32_t channels, const DaiImage* offsets);
int32_t dai_remap_half_map(const DaiImage* map, const DaiImage* out);
int32_t dai_remap_compose_gather(const DaiImage* outer, const DaiImage* inner, int32_t inner_pitch, const DaiImage* out);

int32_t dai_resize_plan_words(int32_t src_w, int32_t src_h, int32_t dst_w, int32_t dst_h, double fx, double fy, int32_t elem, int32_t channels, int32_t interp, uint32_t* words, int32_t* dst_size);
int32_t dai_resize_plan_init(uint32_t* plan, uint32_t words, int32_t src_w, int32_t src_h, int32_t dst_w, int32_t dst_h, double fx, double fy, int32_t elem, int32_t channels, int32_t interp);
int32_t dai_resize_run(const uint32_t* plan, uint32_t words, const DaiImage* src_img, const DaiImage* dst_img);
int32_t dai_resize_mask_paint(const uint32_t* plan, uint32_t words, const DaiImage* prob, const DaiImage* mask, int32_t unassigned, int32_t value);

int32_t dai_stitch_band_feed(const DaiImage* level, const DaiImage* up, const DaiImage* weight, const DaiImage* dst_img, const DaiImage* dst_weight);
int32_t dai_stitch_normalize(const DaiImage* weight, const DaiImage* img);
int32_t dai_stitch_normalize_add(const DaiImage* weight, const DaiImage* img, const DaiImage* up);
int32_t dai_stitch_finish_bands(const DaiImage* img, const DaiImage* weight, const DaiImage* up, const DaiImage* pano, const DaiImage* out_mask);
int32_t dai_stitch_plain_feed(const DaiImage* img, const DaiImage* mask, const DaiImage* dst_img, const DaiImage* dst_mask);
int32_t dai_stitch_finish(const DaiImage* img, const DaiImage* mask, const DaiImage* weight, const DaiImage* pano, const DaiImage* out_mask);
int32_t dai_stitch_widen(const DaiImage* img, const DaiImage* out);
int32_t dai_stitch_dp_pair(const DaiImage* img1, const DaiImage* mask1, const DaiImage* img2, const DaiImage* mask2, const int32_t* tl, int32_t cost);
int32_t dai_stitch_block_gains(const DaiImage* images, const DaiImage* masks, const int32_t* corners, int32_t count, int32_t block_w, int32_t block_h, double* gains_out, int32_t gains_len);
int32_t dai_stitch_apply_gain(const DaiImage* image, const DaiImage* gain);
int32_t dai_stitch_seam_gradients(const DaiImage* img, const DaiImage* dx, const DaiImage* dy);
int32_t dai_stitch_graphcut_pair(const DaiImage* img1, const DaiImage* dx1, const DaiImage* dy1, const DaiImage* mask1, const DaiImage* img2, const DaiImage* dx2, const DaiImage* dy2, const DaiImage* mask2, const int32_t* tl, int32_t cost);
int32_t dai_stitch_voronoi_sources(const DaiImage* mask1, const DaiImage* mask2, const int32_t* tl, const DaiImage* zero1, const DaiImage* zero2);
int32_t dai_stitch_voronoi_cut(const DaiImage* dist1, const DaiImage* dist2, const DaiImage* mask1, const DaiImage* mask2, const int32_t* tl);
int32_t dai_stitch_warp_roi(int32_t kind, float scale, const float* k, const float* r, int32_t width, int32_t height, int32_t* roi);
int32_t dai_stitch_build_maps(int32_t kind, float scale, const float* k, const float* r, int32_t tl_x, int32_t tl_y, const DaiImage* xmap, const DaiImage* ymap);
int32_t dai_stitch_warp_maps(int32_t kind, float scale, const float* k, const float* r, int32_t tl_x, int32_t tl_y, int32_t src_w, int32_t src_h, const DaiImage* xy, const DaiImage* frac, const DaiImage* mask);

int32_t dai_tensor_argmax(const uint8_t* tensor, uint64_t tensor_bytes, int32_t elem, int32_t channels, const uint64_t* strides, double threshold, int32_t background, const DaiImage* dst_img);
int32_t dai_tensor_quantize(const uint8_t* src, uint64_t src_bytes, int32_t src_elem, float scale, float zero_point, uint8_t* dst, uint64_t dst_bytes, int32_t dst_elem);
int32_t dai_tensor_to_image(const float* src, uint64_t src_len, uint8_t* dst, uint64_t dst_len, int32_t channels, int32_t hwc, int32_t planar, int32_t swap_rb);

int32_t dai_warp_affine(const DaiImage* srcs, const DaiImage* dsts, int32_t count, const double* m, const double* values);
int32_t dai_warp_affine_map(const double* m, const DaiImage* xy, const DaiImage* frac);
int32_t dai_warp_perspective_map(const double* m, const DaiImage* xy, const DaiImage* frac);

#ifdef __cplusplus
}
#endif
