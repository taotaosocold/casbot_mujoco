// Copyright 2021 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "param.h"

#include "glfw_adapter.h"

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <atomic>
#include <vector>

#include <mujoco/mujoco.h>
#include "simulate.h"
#include "array_safety.h"

#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#define MUJOCO_PLUGIN_DIR "mujoco_plugin"
#define NUM_MOTORS 25
#define SHM_NAME "/casbot_mujoco_shm"

// Shared memory layout — must match standalone_bridge.cpp exactly
struct SharedData {
    std::atomic<bool> sim_ready;
    std::atomic<bool> bridge_ready;
    double q[NUM_MOTORS];
    double dq[NUM_MOTORS];
    double tau[NUM_MOTORS];
    double q_cmd[NUM_MOTORS];
    double dq_cmd[NUM_MOTORS];
    double tau_ff[NUM_MOTORS];
    double kp[NUM_MOTORS];          // PD stiffness (model values, bus order)
    double kd[NUM_MOTORS];          // PD damping (model values, bus order)
    double imu_quat[4];
    double imu_gyro[3];
    double imu_acc[3];
    double base_vel[3];
    double joy_axes[8];
    int    joy_buttons[16];
};

extern "C"
{
#if defined(_WIN32) || defined(__CYGWIN__)
#include <windows.h>
#else
#if defined(__APPLE__)
#include <mach-o/dyld.h>
#endif
#include <sys/errno.h>
#include <unistd.h>
#endif
}

class ElasticBand
{
public:
  ElasticBand(){};
  void Advance(std::vector<double> x, std::vector<double> dx)
  {
    std::vector<double> delta_x = {0.0, 0.0, 0.0};
    delta_x[0] = point_[0] - x[0];
    delta_x[1] = point_[1] - x[1];
    delta_x[2] = point_[2] - x[2];
    double distance = sqrt(delta_x[0] * delta_x[0] + delta_x[1] * delta_x[1] + delta_x[2] * delta_x[2]);

    std::vector<double> direction = {0.0, 0.0, 0.0};
    direction[0] = delta_x[0] / distance;
    direction[1] = delta_x[1] / distance;
    direction[2] = delta_x[2] / distance;

    double v = dx[0] * direction[0] + dx[1] * direction[1] + dx[2] * direction[2];

    f_[0] = (stiffness_ * (distance - length_) - damping_ * v) * direction[0];
    f_[1] = (stiffness_ * (distance - length_) - damping_ * v) * direction[1];
    f_[2] = (stiffness_ * (distance - length_) - damping_ * v) * direction[2];
  }

  double stiffness_ = 200;
  double damping_ = 100;
  std::vector<double> point_ = {0, 0, 3};
  double length_ = 0.0;
  bool enable_ = true;
  std::vector<double> f_ = {0, 0, 0};
};
inline ElasticBand elastic_band;


namespace
{
  namespace mj = ::mujoco;
  namespace mju = ::mujoco::sample_util;

  const double syncMisalign = 0.1;
  const double simRefreshFraction = 0.7;
  const int kErrorLength = 1024;

  mjModel *m = nullptr;
  mjData *d = nullptr;

  mjtNum *ctrlnoise = nullptr;

  // Shared memory
  SharedData *g_shm = nullptr;

  // Sensor addresses
  int imu_quat_adr = -1;
  int imu_gyro_adr = -1;
  int imu_acc_adr = -1;
  int waist_imu_quat_adr = -1;
  int waist_imu_gyro_adr = -1;
  int waist_imu_acc_adr = -1;
  int frame_vel_adr = -1;

  using Seconds = std::chrono::duration<double>;

  //---------------------------------------- plugin handling -----------------------------------------

  std::string getExecutableDir()
  {
#if defined(_WIN32) || defined(__CYGWIN__)
    constexpr char kPathSep = '\\';
    std::string realpath = [&]() -> std::string
    {
      std::unique_ptr<char[]> realpath(nullptr);
      DWORD buf_size = 128;
      bool success = false;
      while (!success)
      {
        realpath.reset(new (std::nothrow) char[buf_size]);
        if (!realpath)
        {
          std::cerr << "cannot allocate memory to store executable path\n";
          return "";
        }

        DWORD written = GetModuleFileNameA(nullptr, realpath.get(), buf_size);
        if (written < buf_size)
        {
          success = true;
        }
        else if (written == buf_size)
        {
          buf_size *= 2;
        }
        else
        {
          std::cerr << "failed to retrieve executable path: " << GetLastError() << "\n";
          return "";
        }
      }
      return realpath.get();
    }();
#else
    constexpr char kPathSep = '/';
#if defined(__APPLE__)
    std::unique_ptr<char[]> buf(nullptr);
    {
      std::uint32_t buf_size = 0;
      _NSGetExecutablePath(nullptr, &buf_size);
      buf.reset(new char[buf_size]);
      if (!buf)
      {
        std::cerr << "cannot allocate memory to store executable path\n";
        return "";
      }
      if (_NSGetExecutablePath(buf.get(), &buf_size))
      {
        std::cerr << "unexpected error from _NSGetExecutablePath\n";
      }
    }
    const char *path = buf.get();
#else
    const char *path = "/proc/self/exe";
#endif
    std::string realpath = [&]() -> std::string
    {
      std::unique_ptr<char[]> realpath(nullptr);
      std::uint32_t buf_size = 128;
      bool success = false;
      while (!success)
      {
        realpath.reset(new (std::nothrow) char[buf_size]);
        if (!realpath)
        {
          std::cerr << "cannot allocate memory to store executable path\n";
          return "";
        }

        std::size_t written = readlink(path, realpath.get(), buf_size);
        if (written < buf_size)
        {
          realpath.get()[written] = '\0';
          success = true;
        }
        else if (written == -1)
        {
          if (errno == EINVAL)
          {
            return path;
          }

          std::cerr << "error while resolving executable path: " << strerror(errno) << '\n';
          return "";
        }
        else
        {
          buf_size *= 2;
        }
      }
      return realpath.get();
    }();
#endif

    if (realpath.empty())
    {
      return "";
    }

    for (std::size_t i = realpath.size() - 1; i > 0; --i)
    {
      if (realpath.c_str()[i] == kPathSep)
      {
        return realpath.substr(0, i);
      }
    }

    return "";
  }

  void scanPluginLibraries()
  {
    int nplugin = mjp_pluginCount();
    if (nplugin)
    {
      std::printf("Built-in plugins:\n");
      for (int i = 0; i < nplugin; ++i)
      {
        std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
      }
    }

#if defined(_WIN32) || defined(__CYGWIN__)
    const std::string sep = "\\";
#else
    const std::string sep = "/";
#endif

    const std::string executable_dir = getExecutableDir();
    if (executable_dir.empty())
    {
      return;
    }

    const std::string plugin_dir = getExecutableDir() + sep + MUJOCO_PLUGIN_DIR;
    mj_loadAllPluginLibraries(
        plugin_dir.c_str(), +[](const char *filename, int first, int count)
                            {
        std::printf("Plugins registered by library '%s':\n", filename);
        for (int i = first; i < first + count; ++i) {
          std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
        } });
  }

  //-------------------------------------- sensor / PD init -------------------------------------------

  void initSensors()
  {
    imu_quat_adr  = -1;
    imu_gyro_adr  = -1;
    imu_acc_adr   = -1;
    frame_vel_adr = -1;

    for (int i = 0; i < m->nsensor; i++) {
      const char* name = mj_id2name(m, mjOBJ_SENSOR, i);
      if (!name) continue;
      int adr = m->sensor_adr[i];
      if (std::strcmp(name, "base_imu_quat") == 0)        imu_quat_adr  = adr;
      else if (std::strcmp(name, "base_imu_gyro") == 0)   imu_gyro_adr  = adr;
      else if (std::strcmp(name, "base_imu_acc") == 0)    imu_acc_adr   = adr;
      else if (std::strcmp(name, "waist_imu_quat") == 0)  waist_imu_quat_adr = adr;
      else if (std::strcmp(name, "waist_imu_gyro") == 0)  waist_imu_gyro_adr = adr;
      else if (std::strcmp(name, "waist_imu_acc") == 0)   waist_imu_acc_adr  = adr;
      else if (std::strcmp(name, "frame_vel") == 0)       frame_vel_adr = adr;
    }
  }

  void initPDParams()
  {
    // Kp/Kd in bus order (legs 0-11, head 12-13, waist 14, arms 15-24),
    // exact values from ONNX model metadata joint_stiffness/joint_damping.
    static const double model_kp[NUM_MOTORS] = {
      276.311, 276.311, 156.310, 276.311, 156.310, 156.310,
      276.311, 276.311, 156.310, 276.311, 156.310, 156.310,
      0.000, 0.000,
      276.311,
      130.201, 130.201, 96.825, 130.201, 96.825,
      130.201, 130.201, 96.825, 130.201, 96.825
    };
    static const double model_kd[NUM_MOTORS] = {
      17.591, 17.591, 9.951, 17.591, 9.951, 9.951,
      17.591, 17.591, 9.951, 17.591, 9.951, 9.951,
      0.000, 0.000,
      17.591,
      8.289, 8.289, 6.164, 8.289, 6.164,
      8.289, 8.289, 6.164, 8.289, 6.164
    };

    if (g_shm) {
      for (int i = 0; i < NUM_MOTORS; i++) {
        g_shm->kp[i] = model_kp[i];
        g_shm->kd[i] = model_kd[i];
      }
    }
  }

  //-------------------------------------- shared memory I/O ------------------------------------------

  // Float32 truncation helper — matches reference's asFloat32() for numerical consistency
  static inline double asFloat32(double x) {
    return static_cast<double>(static_cast<float>(x));
  }

  void writeSensorsToShm()
  {
    if (!g_shm) return;
    int nu = m->nu;
    for (int i = 0; i < nu && i < NUM_MOTORS; i++) {
      g_shm->q[i]   = asFloat32(d->sensordata[i]);
      g_shm->dq[i]  = asFloat32(d->sensordata[i + nu]);
      g_shm->tau[i] = asFloat32(d->sensordata[i + 2 * nu]);
    }
    // IMU quat from waist_yaw_link (matches robojudo FK torso ref); gyro/acc from base_link
    if (waist_imu_quat_adr >= 0) {
      g_shm->imu_quat[0] = asFloat32(d->sensordata[waist_imu_quat_adr + 0]);
      g_shm->imu_quat[1] = asFloat32(d->sensordata[waist_imu_quat_adr + 1]);
      g_shm->imu_quat[2] = asFloat32(d->sensordata[waist_imu_quat_adr + 2]);
      g_shm->imu_quat[3] = asFloat32(d->sensordata[waist_imu_quat_adr + 3]);
    }
    if (imu_gyro_adr >= 0) {
      g_shm->imu_gyro[0] = asFloat32(d->sensordata[imu_gyro_adr + 0]);
      g_shm->imu_gyro[1] = asFloat32(d->sensordata[imu_gyro_adr + 1]);
      g_shm->imu_gyro[2] = asFloat32(d->sensordata[imu_gyro_adr + 2]);
    }
    if (imu_acc_adr >= 0) {
      g_shm->imu_acc[0] = asFloat32(d->sensordata[imu_acc_adr + 0]);
      g_shm->imu_acc[1] = asFloat32(d->sensordata[imu_acc_adr + 1]);
      g_shm->imu_acc[2] = asFloat32(d->sensordata[imu_acc_adr + 2]);
    }
    if (frame_vel_adr >= 0) {
      g_shm->base_vel[0] = asFloat32(d->sensordata[frame_vel_adr + 0]);
      g_shm->base_vel[1] = asFloat32(d->sensordata[frame_vel_adr + 1]);
      g_shm->base_vel[2] = asFloat32(d->sensordata[frame_vel_adr + 2]);
    }
    g_shm->sim_ready = true;
  }

  void applyPdControl()
  {
    if (!g_shm || !g_shm->bridge_ready) return;

    // --- debug: count mj_step calls between q_cmd updates ---
    static int   step_since_cmd  = 0;
    static double last_q_cmd[NUM_MOTORS] = {0};
    static int   report_count = 0;

    step_since_cmd++;
    bool cmd_changed = false;
    for (int i = 0; i < NUM_MOTORS; i++) {
      if (g_shm->q_cmd[i] != last_q_cmd[i]) {
        cmd_changed = true;
        break;
      }
    }
    if (cmd_changed) {
      if (report_count < 20 || report_count % 100 == 0)
        std::printf("[PD] q_cmd changed, steps since last: %d\n", step_since_cmd);
      step_since_cmd = 0;
      report_count++;
      for (int i = 0; i < NUM_MOTORS; i++) last_q_cmd[i] = g_shm->q_cmd[i];
    }
    // --- end debug ---

    int nu = m->nu;
    for (int i = 0; i < nu && i < NUM_MOTORS; i++) {
      float q_actual_f  = static_cast<float>(d->sensordata[i]);
      float dq_actual_f = static_cast<float>(d->sensordata[i + nu]);
      float tau_ff_f    = static_cast<float>(g_shm->tau_ff[i]);
      float kp_f        = static_cast<float>(g_shm->kp[i]);
      float kd_f        = static_cast<float>(g_shm->kd[i]);
      float q_cmd_f     = static_cast<float>(g_shm->q_cmd[i]);
      float dq_cmd_f    = static_cast<float>(g_shm->dq_cmd[i]);
      d->ctrl[i] = static_cast<double>(
          tau_ff_f + kp_f * (q_cmd_f - q_actual_f)
                   + kd_f * (dq_cmd_f - dq_actual_f));
    }
  }

  //------------------------------------------- simulation -------------------------------------------

  mjModel *LoadModel(const char *file, mj::Simulate &sim)
  {
    char filename[mj::Simulate::kMaxFilenameLength];
    mju::strcpy_arr(filename, file);

    if (!filename[0])
    {
      return nullptr;
    }

    char loadError[kErrorLength] = "";
    mjModel *mnew = 0;
    if (mju::strlen_arr(filename) > 4 &&
        !std::strncmp(filename + mju::strlen_arr(filename) - 4, ".mjb",
                      mju::sizeof_arr(filename) - mju::strlen_arr(filename) + 4))
    {
      mnew = mj_loadModel(filename, nullptr);
      if (!mnew)
      {
        mju::strcpy_arr(loadError, "could not load binary model");
      }
    }
    else
    {
      mnew = mj_loadXML(filename, nullptr, loadError, kErrorLength);
      if (loadError[0])
      {
        int error_length = mju::strlen_arr(loadError);
        if (loadError[error_length - 1] == '\n')
        {
          loadError[error_length - 1] = '\0';
        }
      }
    }

    mju::strcpy_arr(sim.load_error, loadError);

    if (!mnew)
    {
      std::printf("%s\n", loadError);
      return nullptr;
    }

    if (loadError[0])
    {
      std::printf("Model compiled, but simulation warning (paused):\n  %s\n", loadError);
      sim.run = 0;
    }

    return mnew;
  }

  void PhysicsLoop(mj::Simulate &sim)
  {
    std::chrono::time_point<mj::Simulate::Clock> syncCPU;
    mjtNum syncSim = 0;

    while (!sim.exitrequest.load())
    {
      if (sim.droploadrequest.load())
      {
        sim.LoadMessage(sim.dropfilename);
        mjModel *mnew = LoadModel(sim.dropfilename, sim);
        sim.droploadrequest.store(false);

        mjData *dnew = nullptr;
        if (mnew)
          dnew = mj_makeData(mnew);
        if (dnew)
        {
          sim.Load(mnew, dnew, sim.dropfilename);

          mj_deleteData(d);
          mj_deleteModel(m);

          m = mnew;
          d = dnew;
          mj_forward(m, d);

          free(ctrlnoise);
          ctrlnoise = (mjtNum *)malloc(sizeof(mjtNum) * m->nu);
          mju_zero(ctrlnoise, m->nu);

          initSensors();
          initPDParams();
        }
        else
        {
          sim.LoadMessageClear();
        }
      }

      if (sim.uiloadrequest.load())
      {
        sim.uiloadrequest.fetch_sub(1);
        sim.LoadMessage(sim.filename);
        mjModel *mnew = LoadModel(sim.filename, sim);
        mjData *dnew = nullptr;
        if (mnew)
          dnew = mj_makeData(mnew);
        if (dnew)
        {
          sim.Load(mnew, dnew, sim.filename);

          mj_deleteData(d);
          mj_deleteModel(m);

          m = mnew;
          d = dnew;
          mj_forward(m, d);

          free(ctrlnoise);
          ctrlnoise = static_cast<mjtNum *>(malloc(sizeof(mjtNum) * m->nu));
          mju_zero(ctrlnoise, m->nu);

          initSensors();
          initPDParams();
        }
        else
        {
          sim.LoadMessageClear();
        }
      }

      if (sim.run && sim.busywait)
      {
        std::this_thread::yield();
      }
      else
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      {
        const std::unique_lock<std::recursive_mutex> lock(sim.mtx);

        if (m)
        {
          if (sim.run)
          {
            bool stepped = false;

            const auto startCPU = mj::Simulate::Clock::now();

            const auto elapsedCPU = startCPU - syncCPU;
            double elapsedSim = d->time - syncSim;

            if (sim.ctrl_noise_std)
            {
              mjtNum rate = mju_exp(-m->opt.timestep / mju_max(sim.ctrl_noise_rate, mjMINVAL));
              mjtNum scale = sim.ctrl_noise_std * mju_sqrt(1 - rate * rate);

              for (int i = 0; i < m->nu; i++)
              {
                ctrlnoise[i] = rate * ctrlnoise[i] + scale * mju_standardNormal(nullptr);
                d->ctrl[i] = ctrlnoise[i];
              }
            }

            double slowdown = 100 / sim.percentRealTime[sim.real_time_index];

            bool misaligned =
                mju_abs(Seconds(elapsedCPU).count() / slowdown - elapsedSim) > syncMisalign;

            if (elapsedSim < 0 || elapsedCPU.count() < 0 || syncCPU.time_since_epoch().count() == 0 ||
                misaligned || sim.speed_changed)
            {
              syncCPU = startCPU;
              syncSim = d->time;
              sim.speed_changed = false;

              applyPdControl();
              mj_step(m, d);
              stepped = true;
              writeSensorsToShm();
            }
            else
            {
              bool measured = false;
              mjtNum prevSim = d->time;

              double refreshTime = simRefreshFraction / sim.refresh_rate;

              while (Seconds((d->time - syncSim) * slowdown) < mj::Simulate::Clock::now() - syncCPU &&
                     mj::Simulate::Clock::now() - startCPU < Seconds(refreshTime))
              {
                if (!measured && elapsedSim)
                {
                  sim.measured_slowdown =
                      std::chrono::duration<double>(elapsedCPU).count() / elapsedSim;
                  measured = true;
                }

                if (param::config.enable_elastic_band == 1)
                {
                  if (elastic_band.enable_)
                  {
                    std::vector<double> x = {d->qpos[0], d->qpos[1], d->qpos[2]};
                    std::vector<double> dx = {d->qvel[0], d->qvel[1], d->qvel[2]};

                    elastic_band.Advance(x, dx);

                    d->xfrc_applied[param::config.band_attached_link] = elastic_band.f_[0];
                    d->xfrc_applied[param::config.band_attached_link + 1] = elastic_band.f_[1];
                    d->xfrc_applied[param::config.band_attached_link + 2] = elastic_band.f_[2];
                  }
                }

                applyPdControl();
                mj_step(m, d);
                stepped = true;

                if (d->time < prevSim)
                {
                  break;
                }
              }
            }

            if (stepped)
            {
              writeSensorsToShm();
              sim.AddToHistory();
            }
          }
          else
          {
            mj_forward(m, d);
            writeSensorsToShm();
            sim.speed_changed = true;
          }
        }
      }
    }
  }
} // namespace

//-------------------------------------- physics_thread --------------------------------------------

void PhysicsThread(mj::Simulate *sim, const char *filename)
{
  if (filename != nullptr)
  {
    sim->LoadMessage(filename);
    m = LoadModel(filename, *sim);
    if (m)
      d = mj_makeData(m);
    if (d)
    {
      sim->Load(m, d, filename);
      mj_forward(m, d);

      free(ctrlnoise);
      ctrlnoise = static_cast<mjtNum *>(malloc(sizeof(mjtNum) * m->nu));
      mju_zero(ctrlnoise, m->nu);

      initSensors();
      initPDParams();
      std::cout << "[Simulator] Sensors and PD params initialized, nu=" << m->nu << std::endl;
    }
    else
    {
      sim->LoadMessageClear();
    }
  }

  PhysicsLoop(*sim);

  free(ctrlnoise);
  mj_deleteData(d);
  mj_deleteModel(m);

  exit(0);
}

//------------------------------------------ main --------------------------------------------------

#if defined(__APPLE__) && defined(__AVX__)
extern void DisplayErrorDialogBox(const char *title, const char *msg);
static const char *rosetta_error_msg = nullptr;
__attribute__((used, visibility("default"))) extern "C" void _mj_rosettaError(const char *msg)
{
  rosetta_error_msg = msg;
}
#endif

void user_key_cb(GLFWwindow* window, int key, int scancode, int act, int mods) {
  if (!g_shm) return;

  if (act == GLFW_PRESS) {
    // --- Keyboard to joystick mapping ---
    // ENTER -> START button (buttons[7])
    if (key == GLFW_KEY_ENTER) {
      g_shm->joy_buttons[7] = 1;
      std::cout << "[Key] START (ENTER)" << std::endl;
    }
    // 1 -> L2_B (LT + B): back to PASSIVE  (LT=11, B=1 in JoystickCmdReport)
    else if (key == GLFW_KEY_1) {
      g_shm->joy_buttons[11] = 1;
      g_shm->joy_buttons[1] = 1;
      std::cout << "[Key] L2_B -> PASSIVE (1)" << std::endl;
    }
    // 2 -> R2_A (RT + A): FIXEDSTAND -> WBC  (RT=12, A=0 in JoystickCmdReport)
    else if (key == GLFW_KEY_2) {
      g_shm->joy_buttons[12] = 1;
      g_shm->joy_buttons[0] = 1;
      std::cout << "[Key] R2_A -> WBC (2)" << std::endl;
    }
    // 3 -> R1_UP (R1 + dpad_up): FIXEDSTAND -> WBC
    else if (key == GLFW_KEY_3) {
      g_shm->joy_buttons[5] = 1;
      g_shm->joy_axes[7] = -1.0;
      std::cout << "[Key] R1_UP -> WBC (3)" << std::endl;
    }
    // ESC -> SELECT (buttons[6]): exit
    else if (key == GLFW_KEY_ESCAPE) {
      g_shm->joy_buttons[6] = 1;
      std::cout << "[Key] SELECT (ESC)" << std::endl;
    }

    // --- Elastic band controls ---
    if (param::config.enable_elastic_band == 1) {
      if (key == GLFW_KEY_9) {
        elastic_band.enable_ = !elastic_band.enable_;
      } else if (key == GLFW_KEY_7 || key == GLFW_KEY_UP) {
        elastic_band.length_ -= 0.1;
      } else if (key == GLFW_KEY_8 || key == GLFW_KEY_DOWN) {
        elastic_band.length_ += 0.1;
      }
    }

    // --- Reset ---
    if (key == GLFW_KEY_BACKSPACE) {
      mj_resetData(m, d);
      mj_forward(m, d);
    }
  }
  else if (act == GLFW_RELEASE) {
    // Reset all joystick state on key release
    if (key == GLFW_KEY_ENTER) {
      g_shm->joy_buttons[7] = 0;
    }
    else if (key == GLFW_KEY_1) {
      g_shm->joy_buttons[11] = 0;
      g_shm->joy_buttons[1] = 0;
    }
    else if (key == GLFW_KEY_2) {
      g_shm->joy_buttons[12] = 0;
      g_shm->joy_buttons[0] = 0;
    }
    else if (key == GLFW_KEY_3) {
      g_shm->joy_buttons[5] = 0;
      g_shm->joy_axes[7] = 0.0;
    }
    else if (key == GLFW_KEY_ESCAPE) {
      g_shm->joy_buttons[6] = 0;
    }
  }
}

int main(int argc, char **argv)
{
#if defined(__APPLE__) && defined(__AVX__)
  if (rosetta_error_msg)
  {
    DisplayErrorDialogBox("Rosetta 2 is not supported", rosetta_error_msg);
    std::exit(1);
  }
#endif

  std::printf("MuJoCo version %s\n", mj_versionString());
  if (mjVERSION_HEADER != mj_version())
  {
    mju_error("Headers and library have different versions");
  }

  scanPluginLibraries();

  mjvCamera cam;
  mjv_defaultCamera(&cam);

  mjvOption opt;
  mjv_defaultOption(&opt);

  mjvPerturb pert;
  mjv_defaultPerturb(&pert);

  // Load simulation configuration
  std::filesystem::path proj_dir = std::filesystem::path(getExecutableDir());
  param::config.load_from_yaml(proj_dir / "config.yaml");
  param::helper(argc, argv);
  if(param::config.robot_scene.is_relative()) {
    param::config.robot_scene = proj_dir.parent_path() / "casbot_robots" / param::config.robot / param::config.robot_scene;
  }

  // Create shared memory for bridge communication
  int fd = shm_open(SHM_NAME, O_CREAT | O_RDWR, 0666);
  if (fd < 0) {
    std::cerr << "[ERROR] Failed to create shared memory: " << strerror(errno) << std::endl;
    return 1;
  }
  if (ftruncate(fd, sizeof(SharedData)) != 0) {
    std::cerr << "[ERROR] Failed to resize shared memory: " << strerror(errno) << std::endl;
    return 1;
  }
  g_shm = static_cast<SharedData *>(
      mmap(nullptr, sizeof(SharedData), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
  close(fd);

  if (g_shm == MAP_FAILED) {
    std::cerr << "[ERROR] Failed to map shared memory" << std::endl;
    return 1;
  }

  // Initialize shared memory
  memset(g_shm->q_cmd, 0, sizeof(g_shm->q_cmd));
  memset(g_shm->dq_cmd, 0, sizeof(g_shm->dq_cmd));
  memset(g_shm->tau_ff, 0, sizeof(g_shm->tau_ff));
  memset(g_shm->joy_axes, 0, sizeof(g_shm->joy_axes));
  memset(g_shm->joy_buttons, 0, sizeof(g_shm->joy_buttons));
  g_shm->sim_ready = false;
  std::cout << "[Simulator] Shared memory initialized, waiting for bridge..." << std::endl;

  auto sim = std::make_unique<mj::Simulate>(
    std::make_unique<mj::GlfwAdapter>(),
    &cam, &opt, &pert, /* is_passive = */ false);

  // start physics thread (loads model, sets globals m and d)
  std::thread physicsthreadhandle(&PhysicsThread, sim.get(), param::config.robot_scene.c_str());

  // Wait for physics thread to load model
  std::cout << "Waiting for physics to load model..." << std::endl;
  while (!d) {
    usleep(100000);
  }
  std::cout << "Model loaded, starting render loop..." << std::endl;

  int body_id = mj_name2id(m, mjOBJ_BODY, "torso_link");
  if (body_id < 0) {
    body_id = mj_name2id(m, mjOBJ_BODY, "base_link");
  }
  param::config.band_attached_link = 6 * body_id;

  glfwSetKeyCallback(static_cast<mj::GlfwAdapter*>(sim->platform_ui.get())->GetWindow(), user_key_cb);
  sim->RenderLoop();

  physicsthreadhandle.join();

  munmap(g_shm, sizeof(SharedData));
  shm_unlink(SHM_NAME);

  return 0;
}
