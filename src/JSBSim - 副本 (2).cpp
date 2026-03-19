#include "initialization/FGTrim.h"
#include "initialization/FGInitialCondition.h"
#include "FGFDMExec.h"
#include "input_output/FGXMLFileRead.h"
#include "input_output/string_utilities.h"

#include <iostream>
#include <cstdlib>
#include <iomanip>
#include <vector>
#include <cmath>
#include <thread>
#include <chrono>
#include <mutex>
#include <atomic>

// Include for plotting 
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"
#include <GLFW/glfw3.h>

using namespace std;
using namespace JSBSim;

//  Shared Data Structure for Simulation and Graphics
struct SimulationData {
  float time = 0.0f;
  float altitude = 0.0f;
  float tas = 0.0f;
  float pitch = 0.0f;
  float roll = 0.0f;
  float n1 = 0.0f;
  float throttle_pos = 0.0f;
  float throttle_cmd = 0.0f;
};

// Global shared data instance and mutex
SimulationData g_sim_data;
std::mutex g_data_mutex;
std::atomic<bool> g_simulation_running{ true };

void GraphicsThread() {
  if (!glfwInit()) {
    std::cerr << "Failed to initialize GLFW in graphics thread" << std::endl;
    return;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

  GLFWwindow* plot_window = glfwCreateWindow(1200, 800, "JSBSim Real-time Plots", nullptr, nullptr);
  if (plot_window == nullptr) {
    std::cerr << "Failed to create GLFW window in graphics thread" << std::endl;
    glfwTerminate();
    return;
  }
  glfwMakeContextCurrent(plot_window);
  glfwSwapInterval(1); // Enable vsync

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImPlot::CreateContext();
  ImGuiIO& io = ImGui::GetIO(); (void)io;
  ImGui::StyleColorsDark();

  ImGui_ImplGlfw_InitForOpenGL(plot_window, true);
  ImGui_ImplOpenGL3_Init("#version 330");

  std::vector<double> time_data, altitude_data, tas_data, pitch_data, roll_data;

  // Main rendering loop for graphics
  while (!glfwWindowShouldClose(plot_window)) {
    glfwPollEvents();

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    // Lock the mutex only when reading data to update the GUI and add to history
    {
      std::lock_guard<std::mutex> lock(g_data_mutex);
      SimulationData local_data = g_sim_data;

      // Add new data to each vector
      time_data.push_back(local_data.time);
      altitude_data.push_back(local_data.altitude);
      tas_data.push_back(local_data.tas);
      pitch_data.push_back(local_data.pitch);
      roll_data.push_back(local_data.roll);

    }

    ImGui::Begin("Real-time Flight Data");

    // Display current values as text
    ImGui::Text("Time: %.2f s", g_sim_data.time);
    ImGui::Text("Altitude: %.2f m", g_sim_data.altitude);
    ImGui::Text("TAS: %.2f m/s", g_sim_data.tas);
    ImGui::Text("Pitch: %.2f deg", g_sim_data.pitch);
    ImGui::Text("Roll: %.2f deg", g_sim_data.roll);
    ImGui::Separator();

    // Plot Altitude (m)
    if (ImPlot::BeginPlot("Altitude (m)", ImVec2(-1, 0))) {
      ImPlot::SetupAxes("Time (s)", "Altitude (m)");
      ImPlot::SetupAxisLimits(0, 0.0, 60.0, ImPlotCond_Always);
      ImPlot::PlotLine("Altitude", time_data.data(), altitude_data.data(), time_data.size());
      ImPlot::EndPlot();
    }

    // Plot True Airspeed (m/s)
    if (ImPlot::BeginPlot("True Airspeed (m/s)", ImVec2(-1, 0))) {
      ImPlot::SetupAxes("Time (s)", "TAS (m/s)");
      ImPlot::SetupAxisLimits(0, 0.0, 60.0, ImPlotCond_Always);
      ImPlot::PlotLine("TAS (m/s)", time_data.data(), tas_data.data(), time_data.size());
      ImPlot::EndPlot();
    }

    // Plot Pitch Angle (degrees)
    if (ImPlot::BeginPlot("Pitch Angle (deg)", ImVec2(-1, 0))) {
      ImPlot::SetupAxes("Time (s)", "Pitch (deg)");
      ImPlot::SetupAxisLimits(0, 0.0, 60.0, ImPlotCond_Always);
      ImPlot::PlotLine("Theta", time_data.data(), pitch_data.data(), time_data.size());
      ImPlot::EndPlot();
    }

    // Plot Roll Angle (degrees)
    if (ImPlot::BeginPlot("Roll Angle (deg)", ImVec2(-1, 0))) {
      ImPlot::SetupAxes("Time (s)", "Roll (deg)");
      ImPlot::SetupAxisLimits(0, 0.0, 60.0, ImPlotCond_Always);
      ImPlot::PlotLine("Phi", time_data.data(), roll_data.data(), time_data.size());
      ImPlot::EndPlot();
    }

    ImGui::End();

    glViewport(0, 0, 1200, 800);
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    glfwSwapBuffers(plot_window);
  }

  // Cleanup
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImPlot::DestroyContext();
  ImGui::DestroyContext();
  glfwDestroyWindow(plot_window);
  glfwTerminate();

  // Signal the main thread to stop
  g_simulation_running.store(false);
}

int main() {
  // 初始化 JSBSim 执行器
  JSBSim::FGFDMExec FDMExec;

  // 设置 JSBSim 的根目录和模型子目录
  FDMExec.SetRootDir(SGPath("../../jsbsim-master"));
  FDMExec.SetAircraftPath(SGPath("aircraft"));
  FDMExec.SetEnginePath(SGPath("engine"));
  FDMExec.SetSystemsPath(SGPath("systems"));
  FDMExec.SetOutputPath(SGPath("."));

  // 加载脚本
  if (!FDMExec.LoadScript(SGPath("scripts/737_cruise.xml"))) {
    cerr << "Script file scripts/737_cruise.xml was not successfully loaded" << endl;
    return -1;
  }

  // 运行初始条件
  FDMExec.RunIC();

  // 设置仿真步长为 1/60 秒 (约 0.0167s)
  const double SIM_STEP_DT = 1. / 60.;
  FDMExec.Setdt(SIM_STEP_DT);

  // 获取属性管理器并绑定关键数据节点
  auto pm = FDMExec.GetPropertyManager();
  SGPropertyNode* node_time = pm->GetNode("simulation/sim-time-sec");
  SGPropertyNode* node_altitude = pm->GetNode("position/h-sl-meters");
  SGPropertyNode* node_vt_fps = pm->GetNode("velocities/vt-fps");
  SGPropertyNode* node_pitch_rad = pm->GetNode("attitude/theta-rad");
  SGPropertyNode* node_roll_rad = pm->GetNode("attitude/phi-rad");
  SGPropertyNode* node_engine_n1_0 = pm->GetNode("propulsion/engine/n1[0]");
  SGPropertyNode* node_throttle_pos_0 = pm->GetNode("fcs/throttle-pos-norm[0]");
  SGPropertyNode* node_throttle_cmd_0 = pm->GetNode("fcs/throttle-cmd-norm[0]");
  SGPropertyNode* node_throttle_cmd_1 = pm->GetNode("fcs/throttle-cmd-norm[1]");

  if (!node_time || !node_altitude || !node_vt_fps || !node_pitch_rad || !node_roll_rad ||
    !node_engine_n1_0 || !node_throttle_pos_0 || !node_throttle_cmd_0 || !node_throttle_cmd_1) {
    cout << "Error: Could not bind critical property nodes." << endl;
    return 1;
  }

  // 仿真参数
  const double TOTAL_SIM_TIME = 60.0;
  const double RAMP_START = 20.0;
  const double RAMP_DURATION = 5.0;

  cout << fixed << setprecision(2);
  cout << "Starting  simulation for " << TOTAL_SIM_TIME << " seconds..." << endl;
  cout << "Time(s)\tAlt (m)\t\tTAS (m/s)\tPitch (deg)\tRoll (deg)\tN1 (%)\t\tThrottle Pos\tThrottle Cmd" << endl;
  cout << "--------------------------------------------------------------------------------------------------------------" << endl;

  // Start the graphics thread
  std::thread graphics_thread(GraphicsThread);

  auto start_real_time = std::chrono::steady_clock::now();

  // Main simulation
  bool result = true;
  while (result && FDMExec.GetSimTime() < TOTAL_SIM_TIME && g_simulation_running.load()) {
    double sim_time_start_of_step = FDMExec.GetSimTime();

    // External Control
    double thrust_coef_raw = 1.0;
    if (sim_time_start_of_step >= RAMP_START && sim_time_start_of_step < (RAMP_START + RAMP_DURATION)) {
      thrust_coef_raw = 1.0 - (0.3 * (sim_time_start_of_step - RAMP_START) / RAMP_DURATION);
    }
    else if (sim_time_start_of_step >= (RAMP_START + RAMP_DURATION)) {
      thrust_coef_raw = 0.7;
    }

    node_throttle_cmd_0->setDoubleValue(thrust_coef_raw);
    node_throttle_cmd_1->setDoubleValue(thrust_coef_raw);

    // --- Simulate one step (1/60 second) ---
    result = FDMExec.Run();
    if (!result) {
      cerr << "JSBSim Run() failed at time: " << FDMExec.GetSimTime() << endl;
      break;
    }

    // --- Update Shared Data for Graphics ---
    {
      std::lock_guard<std::mutex> lock(g_data_mutex);
      g_sim_data.time = static_cast<float>(FDMExec.GetSimTime());
      g_sim_data.altitude = static_cast<float>(node_altitude->getValue<double>());
      g_sim_data.tas = static_cast<float>(node_vt_fps->getValue<double>() * 0.3048); // fps to m/s
      g_sim_data.pitch = static_cast<float>(node_pitch_rad->getValue<double>() * 180.0 / M_PI); // rad to deg
      g_sim_data.roll = static_cast<float>(node_roll_rad->getValue<double>() * 180.0 / M_PI); // rad to deg
      g_sim_data.n1 = static_cast<float>(node_engine_n1_0->getValue<double>());
      g_sim_data.throttle_pos = static_cast<float>(node_throttle_pos_0->getValue<double>());
      g_sim_data.throttle_cmd = static_cast<float>(node_throttle_cmd_0->getValue<double>());
    }


    cout << FDMExec.GetSimTime() << "\t\t"
      << g_sim_data.altitude << "\t\t"
      << g_sim_data.tas << "\t\t"
      << g_sim_data.pitch << "\t\t"
      << g_sim_data.roll << "\t\t"
      << g_sim_data.n1 << "\t\t"
      << g_sim_data.throttle_pos << "\t\t"
      << g_sim_data.throttle_cmd << endl;

    // Calculate expected real time based on number of steps taken
    int num_steps_taken = static_cast<int>(FDMExec.GetSimTime() / SIM_STEP_DT);
    double target_real_time = num_steps_taken * SIM_STEP_DT;

    auto current_real_time = std::chrono::steady_clock::now();
    auto elapsed_real_time = std::chrono::duration<double>(current_real_time - start_real_time).count();

    if (target_real_time > elapsed_real_time) {
      auto sleep_duration = std::chrono::duration<double>(target_real_time - elapsed_real_time);
      std::this_thread::sleep_for(sleep_duration);
    }
  }

  cout << "--------------------------------------------------------------------------------------------------------------" << endl;
  cout << "Simulation ended." << endl;

  // Stop the graphics thread
  g_simulation_running.store(false);
  if (graphics_thread.joinable()) {
    graphics_thread.join();
  }

  return 0;
}