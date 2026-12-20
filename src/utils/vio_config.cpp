/**
BSD 3-Clause License

This file is part of the Basalt project.
https://gitlab.com/VladyslavUsenko/basalt.git

Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <basalt/utils/assert.h>
#include <basalt/utils/vio_config.h>

#include <fstream>

#include <cereal/archives/json.hpp>
#include <cereal/cereal.hpp>
#include <magic_enum.hpp>

namespace basalt {

VioConfig::VioConfig() {
  // optical_flow_type = "patch";
  optical_flow_type = "frame_to_frame";
  optical_flow_detection_grid_size = 50;
  optical_flow_max_recovered_dist2 = 0.09f;
  optical_flow_pattern = 51;
  optical_flow_max_iterations = 5;
  optical_flow_levels = 3;
  optical_flow_epipolar_error = 0.005;
  optical_flow_skip_frames = 1;

  vio_linearization_type = LinearizationType::ABS_QR;
  vio_sqrt_marg = true;

  vio_max_states = 3;
  vio_max_kfs = 7;
  vio_min_frames_after_kf = 5;
  vio_new_kf_keypoints_thresh = 0.7;

  vio_debug = false;
  vio_extended_logging = false;
  vio_obs_std_dev = 0.5;
  vio_obs_huber_thresh = 1.0;
  vio_min_triangulation_dist = 0.05;
  vio_min_triangulation_parallax_deg = 0.0;
  //  vio_outlier_threshold = 3.0;
  //  vio_filter_iteration = 4;
  vio_max_iterations = 7;
  vio_converge_step = 1e-4;

  vio_enforce_realtime = false;

  vio_use_lm = false;
  vio_lm_lambda_initial = 1e-4;
  vio_lm_lambda_min = 1e-6;
  vio_lm_lambda_max = 1e2;

  vio_scale_jacobian = true;

  vio_init_pose_weight = 1e8;
  vio_init_ba_weight = 1e1;
  vio_init_bg_weight = 1e2;
  vio_init_accel_averaging = false;
  vio_zero_velocity_weight = 0.0;
  vio_zero_motion_pos_std = 0.0;
  vio_zero_motion_rot_std_deg = 0.0;
  vio_local_map_pos_std = 0.0;
  vio_local_map_rot_std_deg = 0.0;
  vio_local_map_pairwise = true;
  vio_global_map_drift_pos_std = 0.0;
  vio_global_map_drift_rot_std_deg = 0.0;
  vio_global_map_drift_refit_m = 0.0;
  vio_global_map_drift_reject_m = 0.0;

  vio_stationary_enable_shoe = true;
  vio_stationary_enable_mahalanobis = true;
  vio_stationary_enable_flow = false;
  vio_stationary_window_s = 0.5;
  vio_stationary_glrt_tol = 6.6;
  vio_stationary_min_consecutive_frames = 2;
  vio_stationary_chisq_tol = 7.81;
  vio_stationary_flow_tol = 0.8;
  vio_stationary_enable_start_latch = false;
  vio_stationary_latch_frames = 3;
  vio_gs_enable = false;
  vio_gs_duration_s = 10.0;
  vio_gs_visual_prior_inertial = false;
  vio_gs_visual_prior_scale_tol = 1.0;
  vio_gs_jump_sigma_rw = 0.0;
  vio_gs_jump_tilt_rw_deg = 0.0;
  vio_gs_dm_delay = 200;
  vio_gs_dm_thresh_scale = 1.02;
  vio_gs_dm_thresh_tilt_deg = 5.0;
  vio_gs_dm_coarse_scale_var = 1.0;
  vio_gs_dm_smooth = true;
  vio_gs_dm_async = true;
  vio_gs_dm_delay_from_motion = false;
  vio_gs_dm_coarse_bg_prior_std = 0.0;
  vio_gs_dm_coarse_ba_prior_std = 0.0;
  vio_gs_dm_coarse_min_keyframes = 6;
  vio_gs_dm_coarse_max_keyframes = 100;
  vio_gs_dm_coarse_step_max = 0.0;
  vio_gs_dm_coarse_converge_step = 0.0;
  vio_gs_dm_coarse_converge_count = 0;
  vio_gravity_prior_std_deg = 0.0;

  vio_marg_lost_landmarks = true;

  vio_kf_marg_feature_ratio = 0.1;

  mapper_obs_std_dev = 0.25;
  mapper_obs_huber_thresh = 1.5;
  mapper_detection_num_points = 800;
  mapper_num_frames_to_match = 30;
  mapper_frames_to_match_threshold = 0.04;
  mapper_min_matches = 20;
  mapper_ransac_threshold = 5e-5;
  mapper_min_track_length = 5;
  mapper_max_hamming_distance = 70;
  mapper_second_best_test_ratio = 1.2;
  mapper_bow_num_bits = 16;
  mapper_min_triangulation_dist = 0.07;
  mapper_no_factor_weights = false;
  mapper_use_factors = true;

  mapper_use_lm = false;
  mapper_lm_lambda_min = 1e-32;
  mapper_lm_lambda_max = 1e2;
  mapper_max_step = 0.0;

  local_mapper_max_local_map_size = 30;
  local_mapper_min_local_map_size = 8;
  local_mapper_min_redundant_observers = 3;
  local_mapper_cull_redundancy_thresh = 0.9;
  local_mapper_min_observed_for_cull = 30;
  local_mapper_max_cull_per_pass = 2;
  local_mapper_opt_iterations = 5;
  local_mapper_filter_outlier_threshold = 3.0;
  local_mapper_max_threads = 0;
  local_mapper_max_span_s = 0.0;
  local_mapper_match_neighbours = 5;
  local_mapper_type = LocalMapperType::VI;
  local_mapper_kf_max_interval_s = 0.3;
  local_mapper_vi_max_imu_span_s = 3.0;
  local_mapper_vi_kf_min_interval_s = 0.3;
  local_mapper_scale_settle_thresh = 0.0;
  local_mapper_scale_settle_count = 3;
  local_mapper_vi_reintegrate_bg_thresh = 0.01;
  local_mapper_vi_active_s = 3.0;
  local_mapper_vi_max_landmarks = 150;
  local_mapper_vi_scale_fuse_w = 0.5;
}

void VioConfig::save(const std::string& filename) {
  std::ofstream os(filename);

  {
    cereal::JSONOutputArchive archive(os);
    archive(*this);
  }
  os.close();
}

void VioConfig::load(const std::string& filename) {
  std::ifstream is(filename);

  {
    cereal::JSONInputArchive archive(is);
    archive(*this);
  }
  is.close();
}
}  // namespace basalt

namespace cereal {

template <class Archive>
std::string save_minimal(const Archive& ar,
                         const basalt::LinearizationType& linearization_type) {
  UNUSED(ar);
  auto name = magic_enum::enum_name(linearization_type);
  return std::string(name);
}

template <class Archive>
void load_minimal(const Archive& ar,
                  basalt::LinearizationType& linearization_type,
                  const std::string& name) {
  UNUSED(ar);

  auto lin_enum = magic_enum::enum_cast<basalt::LinearizationType>(name);

  if (lin_enum.has_value()) {
    linearization_type = lin_enum.value();
  } else {
    std::cerr << "Could not find the LinearizationType for " << name
              << std::endl;
    std::abort();
  }
}

template <class Archive>
std::string save_minimal(const Archive& ar,
                         const basalt::LocalMapperType& local_mapper_type) {
  UNUSED(ar);
  return std::string(magic_enum::enum_name(local_mapper_type));
}

template <class Archive>
void load_minimal(const Archive& ar, basalt::LocalMapperType& local_mapper_type,
                  const std::string& name) {
  UNUSED(ar);
  auto type = magic_enum::enum_cast<basalt::LocalMapperType>(name);
  if (type.has_value()) {
    local_mapper_type = type.value();
  } else {
    std::cerr << "Could not find the LocalMapperType for " << name
              << std::endl;
    std::abort();
  }
}

template <class Archive>
void serialize(Archive& ar, basalt::VioConfig& config) {
  ar(CEREAL_NVP(config.optical_flow_type));
  ar(CEREAL_NVP(config.optical_flow_detection_grid_size));
  ar(CEREAL_NVP(config.optical_flow_max_recovered_dist2));
  ar(CEREAL_NVP(config.optical_flow_pattern));
  ar(CEREAL_NVP(config.optical_flow_max_iterations));
  ar(CEREAL_NVP(config.optical_flow_epipolar_error));
  ar(CEREAL_NVP(config.optical_flow_levels));
  ar(CEREAL_NVP(config.optical_flow_skip_frames));

  ar(CEREAL_NVP(config.vio_linearization_type));
  ar(CEREAL_NVP(config.vio_sqrt_marg));
  ar(CEREAL_NVP(config.vio_max_states));
  ar(CEREAL_NVP(config.vio_max_kfs));
  ar(CEREAL_NVP(config.vio_min_frames_after_kf));
  ar(CEREAL_NVP(config.vio_new_kf_keypoints_thresh));
  ar(CEREAL_NVP(config.vio_debug));
  ar(CEREAL_NVP(config.vio_extended_logging));
  ar(CEREAL_NVP(config.vio_max_iterations));
  ar(CEREAL_NVP(config.vio_converge_step));
  //  ar(CEREAL_NVP(config.vio_outlier_threshold));
  //  ar(CEREAL_NVP(config.vio_filter_iteration));

  ar(CEREAL_NVP(config.vio_obs_std_dev));
  ar(CEREAL_NVP(config.vio_obs_huber_thresh));
  ar(CEREAL_NVP(config.vio_min_triangulation_dist));
  ar(CEREAL_NVP(config.vio_min_triangulation_parallax_deg));

  ar(CEREAL_NVP(config.vio_enforce_realtime));

  ar(CEREAL_NVP(config.vio_use_lm));
  ar(CEREAL_NVP(config.vio_lm_lambda_initial));
  ar(CEREAL_NVP(config.vio_lm_lambda_min));
  ar(CEREAL_NVP(config.vio_lm_lambda_max));

  ar(CEREAL_NVP(config.vio_scale_jacobian));

  ar(CEREAL_NVP(config.vio_init_pose_weight));
  ar(CEREAL_NVP(config.vio_init_ba_weight));
  ar(CEREAL_NVP(config.vio_init_bg_weight));
  ar(CEREAL_NVP(config.vio_init_accel_averaging));
  ar(CEREAL_NVP(config.vio_zero_velocity_weight));
  ar(CEREAL_NVP(config.vio_zero_motion_pos_std));
  ar(CEREAL_NVP(config.vio_zero_motion_rot_std_deg));
  ar(CEREAL_NVP(config.vio_local_map_pos_std));
  ar(CEREAL_NVP(config.vio_local_map_rot_std_deg));
  ar(CEREAL_NVP(config.vio_local_map_pairwise));
  ar(CEREAL_NVP(config.vio_global_map_drift_pos_std));
  ar(CEREAL_NVP(config.vio_global_map_drift_rot_std_deg));
  ar(CEREAL_NVP(config.vio_global_map_drift_refit_m));
  ar(CEREAL_NVP(config.vio_global_map_drift_reject_m));

  ar(CEREAL_NVP(config.vio_stationary_enable_shoe));
  ar(CEREAL_NVP(config.vio_stationary_enable_mahalanobis));
  ar(CEREAL_NVP(config.vio_stationary_enable_flow));
  ar(CEREAL_NVP(config.vio_stationary_window_s));
  ar(CEREAL_NVP(config.vio_stationary_glrt_tol));
  ar(CEREAL_NVP(config.vio_stationary_min_consecutive_frames));
  ar(CEREAL_NVP(config.vio_stationary_chisq_tol));
  ar(CEREAL_NVP(config.vio_stationary_flow_tol));
  ar(CEREAL_NVP(config.vio_stationary_enable_start_latch));
  ar(CEREAL_NVP(config.vio_stationary_latch_frames));
  ar(CEREAL_NVP(config.vio_gs_enable));
  ar(CEREAL_NVP(config.vio_gs_duration_s));
  ar(CEREAL_NVP(config.vio_gs_dm_delay));
  ar(CEREAL_NVP(config.vio_gs_dm_thresh_scale));
  ar(CEREAL_NVP(config.vio_gs_dm_thresh_tilt_deg));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_scale_var));
  ar(CEREAL_NVP(config.vio_gs_dm_smooth));
  ar(CEREAL_NVP(config.vio_gs_dm_async));
  ar(CEREAL_NVP(config.vio_gs_dm_delay_from_motion));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_bg_prior_std));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_ba_prior_std));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_min_keyframes));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_max_keyframes));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_step_max));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_converge_step));
  ar(CEREAL_NVP(config.vio_gs_dm_coarse_converge_count));
  ar(CEREAL_NVP(config.vio_gs_visual_prior_inertial));
  ar(CEREAL_NVP(config.vio_gs_visual_prior_scale_tol));
  ar(CEREAL_NVP(config.vio_gs_jump_sigma_rw));
  ar(CEREAL_NVP(config.vio_gs_jump_tilt_rw_deg));
  ar(CEREAL_NVP(config.vio_gravity_prior_std_deg));

  ar(CEREAL_NVP(config.vio_marg_lost_landmarks));
  ar(CEREAL_NVP(config.vio_kf_marg_feature_ratio));

  ar(CEREAL_NVP(config.mapper_obs_std_dev));
  ar(CEREAL_NVP(config.mapper_obs_huber_thresh));
  ar(CEREAL_NVP(config.mapper_detection_num_points));
  ar(CEREAL_NVP(config.mapper_num_frames_to_match));
  ar(CEREAL_NVP(config.mapper_frames_to_match_threshold));
  ar(CEREAL_NVP(config.mapper_min_matches));
  ar(CEREAL_NVP(config.mapper_ransac_threshold));
  ar(CEREAL_NVP(config.mapper_min_track_length));
  ar(CEREAL_NVP(config.mapper_max_hamming_distance));
  ar(CEREAL_NVP(config.mapper_second_best_test_ratio));
  ar(CEREAL_NVP(config.mapper_bow_num_bits));
  ar(CEREAL_NVP(config.mapper_min_triangulation_dist));
  ar(CEREAL_NVP(config.mapper_no_factor_weights));
  ar(CEREAL_NVP(config.mapper_use_factors));

  ar(CEREAL_NVP(config.mapper_use_lm));
  ar(CEREAL_NVP(config.mapper_lm_lambda_min));
  ar(CEREAL_NVP(config.mapper_lm_lambda_max));
  ar(CEREAL_NVP(config.mapper_max_step));

  ar(CEREAL_NVP(config.local_mapper_max_local_map_size));
  ar(CEREAL_NVP(config.local_mapper_min_local_map_size));
  ar(CEREAL_NVP(config.local_mapper_min_redundant_observers));
  ar(CEREAL_NVP(config.local_mapper_cull_redundancy_thresh));
  ar(CEREAL_NVP(config.local_mapper_min_observed_for_cull));
  ar(CEREAL_NVP(config.local_mapper_max_cull_per_pass));
  ar(CEREAL_NVP(config.local_mapper_opt_iterations));
  ar(CEREAL_NVP(config.local_mapper_filter_outlier_threshold));
  ar(CEREAL_NVP(config.local_mapper_max_threads));
  ar(CEREAL_NVP(config.local_mapper_max_span_s));
  ar(CEREAL_NVP(config.local_mapper_match_neighbours));
  ar(CEREAL_NVP(config.local_mapper_type));
  ar(CEREAL_NVP(config.local_mapper_kf_max_interval_s));
  ar(CEREAL_NVP(config.local_mapper_vi_max_imu_span_s));
  ar(CEREAL_NVP(config.local_mapper_vi_kf_min_interval_s));
  ar(CEREAL_NVP(config.local_mapper_scale_settle_thresh));
  ar(CEREAL_NVP(config.local_mapper_scale_settle_count));
  ar(CEREAL_NVP(config.local_mapper_vi_reintegrate_bg_thresh));
  ar(CEREAL_NVP(config.local_mapper_vi_active_s));
  ar(CEREAL_NVP(config.local_mapper_vi_max_landmarks));
  ar(CEREAL_NVP(config.local_mapper_vi_scale_fuse_w));
}
}  // namespace cereal
