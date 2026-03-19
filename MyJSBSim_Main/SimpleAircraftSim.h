#ifndef SIMPLE_AIRCRAFT_SIM_H
#define SIMPLE_AIRCRAFT_SIM_H

#include <string>

namespace JSBSim { class FGFDMExec; }
class SGPropertyNode;

class SimpleAircraftSim {
public:
  SimpleAircraftSim();
  ~SimpleAircraftSim();

  SimpleAircraftSim(const SimpleAircraftSim&) = delete;
  SimpleAircraftSim& operator=(const SimpleAircraftSim&) = delete;
  SimpleAircraftSim(SimpleAircraftSim&&) = delete;
  SimpleAircraftSim& operator=(SimpleAircraftSim&&) = delete;

  // Loads an aircraft model script.
  // This method sets up the initial conditions and prepares the simulation.
  // Returns true if the script was loaded and initialized successfully, false otherwise.
  bool LoadScript(const std::string& script_path, const std::string& jsbsim_root_path);

  // Advances the simulation by one frame/update cycle.
  // Returns true if the simulation is still active and the step was successful, false otherwise.
  bool RunFrame();

  // Sets the simulation timestep.
  // dt: The timestep in seconds.
  void SetTimestep(double dt);

  // Gets the current altitude.
  // Returns the altitude in meters.
  double GetAltitude() const;

  // Gets the current true airspeed (TAS).
  // Returns the TAS in meters.
  double GetTrueAirspeed() const;

  // Gets the current pitch angle.
// Returns the pitch angle in radians.
  double GetPitchAngle() const;

  // Gets the current roll angle.
  // Returns the roll angle in radians.
  double GetRollAngle() const;

  // Gets the current simulation time.
  // Returns the elapsed simulation time.
  double GetSimTime() const;

private:
  JSBSim::FGFDMExec* fdm_exec_;

  SGPropertyNode* node_altitude_meters_{ nullptr };
  SGPropertyNode* node_velocity_fps_{ nullptr };
  SGPropertyNode* node_sim_time_sec_{ nullptr };
  SGPropertyNode* node_pitch_rad_{ nullptr }; 
  SGPropertyNode* node_roll_rad_{ nullptr };

  bool is_loaded_{ false };

  void InitializeInternal();
};

#endif // SIMPLE_AIRCRAFT_SIM_H