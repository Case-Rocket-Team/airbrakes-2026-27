// Copyright(c) 2026 Jmaster101.All Rights Reserved;

#include "PythonBindEKF.h"
#include "kalman_filter/extended_kalman_filter.h"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;

ExtendedKalmanFilter::ExtendedKalmanFilter(const ekf_settings* settings,
        vec3f local_down,
        vec3f local_magn_gauss,
        u32 timestamp_us) {

  EKF = new extended_kalman_filter{};
  ekf_init(EKF, settings, local_down, local_magn_gauss, timestamp_us);

}

ExtendedKalmanFilter::~ExtendedKalmanFilter() {
  free(EKF);
}

void ExtendedKalmanFilter::inject_imu(vec3f accel_fps2, vec3f gyro_radps, u32 timestamp_us) {
  ekf_inject_imu(EKF, accel_fps2, gyro_radps, timestamp_us);
}

void ExtendedKalmanFilter::inject_baro(f32 altitude_ft, u32 timestamp_us) {
  ekf_inject_baro(EKF, altitude_ft, timestamp_us);
}

void ExtendedKalmanFilter::inject_magn(vec3f magn_north_gauss, u32 timestamp_us) {
  ekf_inject_magn(EKF, magn_north_gauss, timestamp_us);
}

void ExtendedKalmanFilter::inject_gnss(vec3f pos_ft, u32 timestamp_us) {
  ekf_inject_gnss(EKF, pos_ft, timestamp_us);
}

ekf_nominal_state ExtendedKalmanFilter::get_nominal_state() { return EKF->nominal_state; }

f32* ExtendedKalmanFilter::get_state_covar() {
  return EKF->state_covar;
}

static ekf_settings setSettings(f32 accel_var_f2ps4, f32 accel_bias_var_f2ps4,
                                f32 gyro_var_rad2ps2, f32 gyro_bias_var_rad2ps2,
                                f32 baro_var_ft2,
                                std::array<f32, 9> &magn_covar_gauss2,
                                f32 magn_bias_var_gauss2,
                                std::array<f32, 9> &gnss_covar_ft2) {

  // setup
  printf("hello from C++\n");
  ekf_settings settings{};

  // set the ones that don't cause issues
  settings.accel_var_f2ps4 = accel_var_f2ps4;
  settings.accel_bias_var_f2ps4 = accel_bias_var_f2ps4;
  settings.gyro_var_rad2ps2 = gyro_var_rad2ps2;
  settings.gyro_bias_var_rad2ps2 = gyro_bias_var_rad2ps2;
  settings.baro_var_ft2 = baro_var_ft2;
  settings.magn_bias_var_gauss2 = magn_bias_var_gauss2;

  // set the array to work
  for (int i = 0; i < 9; i++) {
    settings.magn_covar_gauss2[i] = magn_covar_gauss2[i];
    settings.gnss_covar_ft2[i] = gnss_covar_ft2[i];
  }
  return settings;
}
vec3f loadvec3f(float x, float y, float z) { return {x, y, z}; }

quatf loadquatf(float w, float x, float y, float z) { return {w, x, y, z}; }

PYBIND11_MODULE(PythonBindingEKF, m) {

  py::class_<ekf_nominal_state>(m, "ekf_nominal_state")
      .def(py::init<>())
      .def_readwrite("attitude", &ekf_nominal_state::attitude)
      .def_readwrite("vel_fps", &ekf_nominal_state::vel_fps)
      .def_readwrite("pos_ft", &ekf_nominal_state::pos_ft)
      .def_readwrite("gyro_bias_radps", &ekf_nominal_state::gyro_bias_radps)
      .def_readwrite("accel_bias_fps2", &ekf_nominal_state::accel_bias_fps2)
      .def_readwrite("magn_bias_gauss", &ekf_nominal_state::magn_bias_gauss);

  py::class_<ekf_settings>(m, "ekf_settings")
      .def(py::init<>())
      .def(py::init(&setSettings), py::arg("accel_var_f2ps4"),
           py::arg("accel_bias_var_f2ps4"), py::arg("gyro_var_rad2ps2"),
           py::arg("gyro_bias_var_rad2ps2"), py::arg("baro_var_ft2"),
           py::arg("magn_covar_gauss2"), py::arg("magn_bias_var_gauss2"),
           py::arg("gnss_covar_ft2"))
      .def_readwrite("accel_var_f2ps4", &ekf_settings::accel_var_f2ps4)
      .def_readwrite("accel_bias_var_f2ps4",
                     &ekf_settings::accel_bias_var_f2ps4)
      .def_readwrite("gyro_var_rad2ps2", &ekf_settings::gyro_var_rad2ps2)
      .def_readwrite("gyro_bias_var_rad2ps2",
                     &ekf_settings::gyro_bias_var_rad2ps2)
      .def_readwrite("baro_var_ft2", &ekf_settings::baro_var_ft2)
      .def_readwrite("magn_bias_var_gauss2",
                     &ekf_settings::magn_bias_var_gauss2)
      .def_property(
          "gnss_covar_ft2",
          [](const ekf_settings &s) {
            return py::array_t<float>({9}, {sizeof(float)}, s.gnss_covar_ft2);
          },
          [](ekf_settings &s, py::array_t<float> arr) {
            auto buf = arr.request();
            if (buf.size != 9)
              throw std::runtime_error("gnss_covar_ft2 must have 9 elements");
            std::memcpy(s.gnss_covar_ft2, buf.ptr, 9 * sizeof(float));
          })
      .def_property(
          "magn_covar_gauss2",
          [](const ekf_settings &s) {
            return py::array_t<float>({9}, {sizeof(float)},
                                      s.magn_covar_gauss2);
          },
          [](ekf_settings &s, py::array_t<float> arr) {
            auto buf = arr.request();
            if (buf.size != 9)
              throw std::runtime_error(
                  "magn_covar_gauss2 must have 9 elements");
            std::memcpy(s.magn_covar_gauss2, buf.ptr, 9 * sizeof(float));
          });

  py::class_<ekf_control_input>(m, "ekf_control_input")
      .def(py::init<>())
      .def_readwrite("accel_fps2", &ekf_control_input::accel_fps2)
      .def_readwrite("gyro_radps", &ekf_control_input::gyro_radps)
      .def_property(
          "v",
          [](const ekf_control_input &s) {
            return py::array_t<float>({6}, {sizeof(float)}, s.v);
          },
          [](ekf_control_input &s, py::array_t<float> arr) {
            auto buf = arr.request();
            if (buf.size != 6)
              throw std::runtime_error(
                  "magn_covar_gauss2 must have 6 elements");
            std::memcpy(s.v, buf.ptr, 6 * sizeof(float));
          });

  py::class_<extended_kalman_filter>(m, "extended_kalman_filter")
      .def(py::init<>())
      .def_readwrite("nominal_state", &extended_kalman_filter::nominal_state)
      .def_readwrite("settings", &extended_kalman_filter::settings)
      .def_readwrite("state_time_us", &extended_kalman_filter::state_time_us)
      .def_readwrite("control_input", &extended_kalman_filter::control_input)
      .def_property(
          "state_covar",
          [](const extended_kalman_filter &s) {
            return py::array_t<float>({EKF_STATE_DIM * EKF_STATE_DIM},
                                      {sizeof(float)}, s.state_covar);
          },
          [](extended_kalman_filter &s, py::array_t<float> arr) {
            auto buf = arr.request();
            if (buf.size != EKF_STATE_DIM * EKF_STATE_DIM)
              throw std::runtime_error(
                  "magn_covar_gauss2 must have 6 elements");
            std::memcpy(s.state_covar, buf.ptr,
                        EKF_STATE_DIM * EKF_STATE_DIM * sizeof(float));
          });

  py::class_<vec3f>(m, "vec3f")
      .def(py::init(&loadvec3f))
      .def_readwrite("x", &vec3f::x)
      .def_readwrite("y", &vec3f::y)
      .def_readwrite("z", &vec3f::z);
  py::class_<quatf>(m, "quatf")
      .def(py::init(&loadquatf))
      .def_readwrite("x", &quatf::x)
      .def_readwrite("y", &quatf::y)
      .def_readwrite("z", &quatf::z)
      .def_readwrite("w", &quatf::w);
  m.def("ekf_init", &ekf_init);

  py::class_<ExtendedKalmanFilter>(m, "ExtendedKalmanFilter")
  .def(py::init<const ekf_settings* , vec3f, vec3f, u32>(), py::arg("settings"), py::arg("local_down"),
         py::arg("local_magn_gauss"), py::arg("timestamp_us"))
      .def("inject_baro", &ExtendedKalmanFilter::inject_baro)
      .def("inject_gnss", &ExtendedKalmanFilter::inject_gnss)
      .def("inject_imu", &ExtendedKalmanFilter::inject_imu)
      .def("inject_magn", &ExtendedKalmanFilter::inject_magn)
      .def("get_nominal_state", &ExtendedKalmanFilter::get_nominal_state)
      .def("get_state_covar", &ExtendedKalmanFilter::get_state_covar);

  m.def("quatf_conj", &quatf_conj);
  m.def("quatf_rot_vec3f", &quatf_rot_vec3f);
}
