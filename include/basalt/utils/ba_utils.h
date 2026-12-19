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
#pragma once

#include <basalt/utils/sophus_utils.hpp>
#include <basalt/vi_estimator/landmark_database.h>

namespace basalt {

template <class Scalar>
Sophus::SE3<Scalar> computeRelPose(
    const Sophus::SE3<Scalar>& T_w_i_h, const Sophus::SE3<Scalar>& T_i_c_h,
    const Sophus::SE3<Scalar>& T_w_i_t, const Sophus::SE3<Scalar>& T_i_c_t,
    Sophus::Matrix6<Scalar>* d_rel_d_h = nullptr,
    Sophus::Matrix6<Scalar>* d_rel_d_t = nullptr) {
  Sophus::SE3<Scalar> tmp2 = (T_i_c_t).inverse();

  Sophus::SE3<Scalar> T_t_i_h_i;
  T_t_i_h_i.so3() = T_w_i_t.so3().inverse() * T_w_i_h.so3();
  T_t_i_h_i.translation() =
      T_w_i_t.so3().inverse() * (T_w_i_h.translation() - T_w_i_t.translation());

  Sophus::SE3<Scalar> tmp = tmp2 * T_t_i_h_i;
  Sophus::SE3<Scalar> res = tmp * T_i_c_h;

  if (d_rel_d_h) {
    Sophus::Matrix3<Scalar> R = T_w_i_h.so3().inverse().matrix();

    Sophus::Matrix6<Scalar> RR;
    RR.setZero();
    RR.template topLeftCorner<3, 3>() = R;
    RR.template bottomRightCorner<3, 3>() = R;

    *d_rel_d_h = tmp.Adj() * RR;
  }

  if (d_rel_d_t) {
    Sophus::Matrix3<Scalar> R = T_w_i_t.so3().inverse().matrix();

    Sophus::Matrix6<Scalar> RR;
    RR.setZero();
    RR.template topLeftCorner<3, 3>() = R;
    RR.template bottomRightCorner<3, 3>() = R;

    *d_rel_d_t = -tmp2.Adj() * RR;
  }

  return res;
}

template <class Scalar>
Sophus::SE3<Scalar> computeRelPoseGS(
    const Sophus::SE3<Scalar>& T_w_i_h, const Sophus::SE3<Scalar>& T_i_c_h,
    const Sophus::SE3<Scalar>& T_w_i_t, const Sophus::SE3<Scalar>& T_i_c_t,
    Scalar scale, Sophus::Matrix6<Scalar>* d_rel_d_h = nullptr,
    Sophus::Matrix6<Scalar>* d_rel_d_t = nullptr,
    Sophus::Vector6<Scalar>* d_rel_d_logscale = nullptr) {
  Sophus::SE3<Scalar> tmp2 = (T_i_c_t).inverse();

  const Eigen::Matrix<Scalar, 3, 1> tau =
      T_w_i_t.so3().inverse() *
      (T_w_i_h.translation() - T_w_i_t.translation());

  Sophus::SE3<Scalar> T_t_i_h_i;
  T_t_i_h_i.so3() = T_w_i_t.so3().inverse() * T_w_i_h.so3();
  T_t_i_h_i.translation() = scale * tau;

  Sophus::SE3<Scalar> tmp = tmp2 * T_t_i_h_i;
  Sophus::SE3<Scalar> res = tmp * T_i_c_h;

  Sophus::Matrix6<Scalar> Ds = Sophus::Matrix6<Scalar>::Identity();
  Ds.template topLeftCorner<3, 3>() *= scale;

  if (d_rel_d_h) {
    Sophus::Matrix3<Scalar> R = T_w_i_h.so3().inverse().matrix();

    Sophus::Matrix6<Scalar> RR;
    RR.setZero();
    RR.template topLeftCorner<3, 3>() = R;
    RR.template bottomRightCorner<3, 3>() = R;

    *d_rel_d_h = tmp.Adj() * Ds * RR;
  }

  if (d_rel_d_t) {
    Sophus::Matrix3<Scalar> R = T_w_i_t.so3().inverse().matrix();

    Sophus::Matrix6<Scalar> RR;
    RR.setZero();
    RR.template topLeftCorner<3, 3>() = R;
    RR.template bottomRightCorner<3, 3>() = R;

    *d_rel_d_t = -tmp2.Adj() * Ds * RR;
  }

  if (d_rel_d_logscale) {
    d_rel_d_logscale->setZero();
    d_rel_d_logscale->template head<3>() = tmp2.so3() * (scale * tau);
  }

  return res;
}

// Decoupled residual of the relative pose T_w_j^-1 * T_w_i, with its
// translation multiplied by scale, against the measurement T_i_j, and its
// Jacobians on the left world increments of both poses and on the log scale.
template <class Scalar>
Sophus::Vector6<Scalar> relPoseErrorGS(
    const Sophus::SE3<Scalar>& T_i_j, const Sophus::SE3<Scalar>& T_w_i,
    const Sophus::SE3<Scalar>& T_w_j, Scalar scale,
    Sophus::Matrix6<Scalar>* d_res_d_T_w_i = nullptr,
    Sophus::Matrix6<Scalar>* d_res_d_T_w_j = nullptr,
    Sophus::Vector6<Scalar>* d_res_d_logscale = nullptr) {
  Sophus::SE3<Scalar> T_j_i = T_w_j.inverse() * T_w_i;
  T_j_i.translation() *= scale;
  Sophus::Vector6<Scalar> res = Sophus::se3_logd(T_i_j * T_j_i);

  if (d_res_d_T_w_i || d_res_d_T_w_j) {
    Sophus::Matrix6<Scalar> J;
    Sophus::rightJacobianInvSE3Decoupled(res, J);

    Sophus::Matrix3<Scalar> R = T_w_i.so3().inverse().matrix();

    Sophus::Matrix6<Scalar> Adj;
    Adj.setZero();
    Adj.template topLeftCorner<3, 3>() = scale * R;
    Adj.template bottomRightCorner<3, 3>() = R;

    if (d_res_d_T_w_i) {
      *d_res_d_T_w_i = J * Adj;
    }

    if (d_res_d_T_w_j) {
      Adj.template topRightCorner<3, 3>() =
          Sophus::SO3<Scalar>::hat(T_j_i.inverse().translation()) * R;
      *d_res_d_T_w_j = -J * Adj;
    }
  }

  if (d_res_d_logscale) {
    d_res_d_logscale->setZero();
    d_res_d_logscale->template head<3>() = T_i_j.so3() * T_j_i.translation();
  }

  return res;
}

// Pose error of T_w_k carried into the world m by the translation and yaw
// T_m_w, against T_m_k, with its Jacobian in the left world increment of
// T_m_w restricted to its translation and its rotation about the world z
// axis.
template <class Scalar>
Sophus::Vector6<Scalar> driftPoseError(
    const Sophus::SE3<Scalar>& T_m_w, const Sophus::SE3<Scalar>& T_w_k,
    const Sophus::SE3<Scalar>& T_m_k,
    Eigen::Matrix<Scalar, 6, 4>* d_res_d_drift = nullptr) {
  const Sophus::SE3<Scalar> T_c = T_m_w * T_w_k;
  Sophus::Matrix6<Scalar> d_res_d_T_c;
  const Sophus::Vector6<Scalar> res = relPoseErrorGS<Scalar>(
      Sophus::SE3<Scalar>(), T_c, T_m_k, Scalar(1),
      d_res_d_drift ? &d_res_d_T_c : nullptr);

  if (d_res_d_drift) {
    // A yaw of T_m_w moves the corrected position by e_z x q.
    const Eigen::Matrix<Scalar, 3, 1> q =
        T_c.translation() - T_m_w.translation();
    Eigen::Matrix<Scalar, 6, 4> M;
    M.setZero();
    M.template topLeftCorner<3, 3>().setIdentity();
    M(0, 3) = -q.y();
    M(1, 3) = q.x();
    M(5, 3) = Scalar(1);
    *d_res_d_drift = d_res_d_T_c * M;
  }

  return res;
}

template <class Scalar, class CamT>
inline bool linearizePoint(
    const Eigen::Matrix<Scalar, 2, 1>& kpt_obs, const Keypoint<Scalar>& kpt_pos,
    const Eigen::Matrix<Scalar, 4, 4>& T_t_h, const CamT& cam,
    Eigen::Matrix<Scalar, 2, 1>& res,
    Eigen::Matrix<Scalar, 2, POSE_SIZE>* d_res_d_xi = nullptr,
    Eigen::Matrix<Scalar, 2, 3>* d_res_d_p = nullptr,
    Eigen::Matrix<Scalar, 4, 1>* proj = nullptr) {
  static_assert(std::is_same_v<typename CamT::Scalar, Scalar>);

  // Todo implement without jacobians
  Eigen::Matrix<Scalar, 4, 2> Jup;
  Eigen::Matrix<Scalar, 4, 1> p_h_3d;
  p_h_3d = StereographicParam<Scalar>::unproject(kpt_pos.direction, &Jup);
  p_h_3d[3] = kpt_pos.inv_dist;

  const Eigen::Matrix<Scalar, 4, 1> p_t_3d = T_t_h * p_h_3d;

  Eigen::Matrix<Scalar, 2, 4> Jp;
  bool valid = cam.project(p_t_3d, res, &Jp);
  valid &= res.array().isFinite().all();

  if (!valid) {
    //      std::cerr << " Invalid projection! kpt_pos.dir "
    //                << kpt_pos.dir.transpose() << " kpt_pos.id " <<
    //                kpt_pos.id
    //                << " idx " << kpt_obs.kpt_id << std::endl;

    //      std::cerr << "T_t_h\n" << T_t_h << std::endl;
    //      std::cerr << "p_h_3d\n" << p_h_3d.transpose() << std::endl;
    //      std::cerr << "p_t_3d\n" << p_t_3d.transpose() << std::endl;

    return false;
  }

  if (proj) {
    proj->template head<2>() = res;
    (*proj)[2] = p_t_3d[3] / p_t_3d.template head<3>().norm();
  }
  res -= kpt_obs;

  if (d_res_d_xi) {
    Eigen::Matrix<Scalar, 4, POSE_SIZE> d_point_d_xi;
    d_point_d_xi.template topLeftCorner<3, 3>() =
        Eigen::Matrix<Scalar, 3, 3>::Identity() * kpt_pos.inv_dist;
    d_point_d_xi.template topRightCorner<3, 3>() =
        -Sophus::SO3<Scalar>::hat(p_t_3d.template head<3>());
    d_point_d_xi.row(3).setZero();

    *d_res_d_xi = Jp * d_point_d_xi;
  }

  if (d_res_d_p) {
    Eigen::Matrix<Scalar, 4, 3> Jpp;
    Jpp.setZero();
    Jpp.template block<3, 2>(0, 0) = T_t_h.template topLeftCorner<3, 4>() * Jup;
    Jpp.col(2) = T_t_h.col(3);

    *d_res_d_p = Jp * Jpp;
  }

  return true;
}

}  // namespace basalt
