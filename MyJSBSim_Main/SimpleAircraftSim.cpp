#include "SimpleAircraftSim.h"
#include <iostream>
#include <stdexcept>
#include "FGFDMExec.h"
#include "input_output/FGXMLFileRead.h"
#include "input_output/FGPropertyManager.h"
#include "math/FGColumnVector3.h"
#include "initialization/FGInitialCondition.h"

SimpleAircraftSim::SimpleAircraftSim() : fdm_exec_(nullptr) {
  InitializeInternal();
}

SimpleAircraftSim::~SimpleAircraftSim() {
  if (fdm_exec_) {
    delete fdm_exec_;
    fdm_exec_ = nullptr;
  }
}

void SimpleAircraftSim::InitializeInternal() {
  fdm_exec_ = new JSBSim::FGFDMExec();
  if (!fdm_exec_) {
    throw std::runtime_error("Failed to initialize JSBSim FDM Executive.");
  }
}

bool SimpleAircraftSim::LoadScript(const std::string& script_path, const std::string& jsbsim_root_path) {
  if (!fdm_exec_) return false;

  try {
    fdm_exec_->SetRootDir(SGPath(jsbsim_root_path));
    fdm_exec_->SetAircraftPath(SGPath("aircraft"));
    fdm_exec_->SetEnginePath(SGPath("engine"));
    fdm_exec_->SetSystemsPath(SGPath("systems"));
    fdm_exec_->SetOutputPath(SGPath("."));

    if (!fdm_exec_->LoadScript(SGPath(script_path))) {
      std::cerr << "Error: Failed to load JSBSim script: " << script_path << std::endl;
      return false;
    }

    fdm_exec_->RunIC();

    auto pm = fdm_exec_->GetPropertyManager();
    node_altitude_meters_ = pm->GetNode("position/h-sl-meters");
    node_velocity_fps_ = pm->GetNode("velocities/vt-fps");
    node_sim_time_sec_ = pm->GetNode("simulation/sim-time-sec");
    node_pitch_rad_ = pm->GetNode("attitude/pitch-rad");
    node_roll_rad_ = pm->GetNode("attitude/roll-rad");

    if (!node_altitude_meters_ || !node_velocity_fps_ || !node_sim_time_sec_ ||
      !node_pitch_rad_ || !node_roll_rad_) {
      std::cerr << "Error: Could not bind critical JSBSim properties." << std::endl;
      return false;
    }

    is_loaded_ = true;
    std::cout << "Successfully loaded JSBSim script: " << script_path << std::endl;
    return true;

  }
  catch (const std::exception& e) {
    std::cerr << "Exception during script loading: " << e.what() << std::endl;
    return false;
  }
}

bool SimpleAircraftSim::RunFrame() {
  if (!is_loaded_ || !fdm_exec_) return false;
  return fdm_exec_->Run();
}

void SimpleAircraftSim::SetTimestep(double dt) {
  if (fdm_exec_) {
    fdm_exec_->Setdt(dt);
  }
}

double SimpleAircraftSim::GetAltitude() const {
  if (!node_altitude_meters_) return 0.0;
  return node_altitude_meters_->getValue<double>();
}

double SimpleAircraftSim::GetTrueAirspeed() const {
  if (!node_velocity_fps_) return 0.0;
  return node_velocity_fps_->getValue<double>() * 0.3048;
}

double SimpleAircraftSim::GetSimTime() const {
  if (!node_sim_time_sec_) return 0.0;
  return node_sim_time_sec_->getValue<double>();
}

double SimpleAircraftSim::GetPitchAngle() const {
  if (!node_pitch_rad_) return 0.0;
  return node_pitch_rad_->getValue<double>();
}

double SimpleAircraftSim::GetRollAngle() const {
  if (!node_roll_rad_) return 0.0;
  return node_roll_rad_->getValue<double>();
}