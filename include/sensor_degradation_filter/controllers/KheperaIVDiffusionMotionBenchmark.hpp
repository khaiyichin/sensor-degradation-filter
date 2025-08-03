#ifndef KHEPERAIV_DIFFUSION_MOTION_BENCHMARK_CONTROLLER_HPP
#define KHEPERAIV_DIFFUSION_MOTION_BENCHMARK_CONTROLLER_HPP

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_sensor.h>
#include <argos3/plugins/robots/generic/control_interface/ci_leds_actuator.h>
#include <argos3/plugins/robots/kheperaiv/control_interface/ci_kheperaiv_ground_sensor.h>
#include <argos3/plugins/robots/kheperaiv/control_interface/ci_kheperaiv_proximity_sensor.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/core/utility/logging/argos_log.h> // for LOGERR, since the controller library is linked privately

#include <unordered_map>

#include "KheperaIVDiffusionMotion.hpp"
#include "algorithms/BenchmarkValentini2016.hpp"

using namespace argos;

class KheperaIVDiffusionMotionBenchmark : public KheperaIVDiffusionMotion
{
public:
    KheperaIVDiffusionMotionBenchmark();

    virtual ~KheperaIVDiffusionMotionBenchmark() {}

    virtual void Init(TConfigurationNode &xml_node);

    virtual void Reset();

    virtual void ControlStep();

    WheelTurningParams GetWheelTurningParams() const { return wheel_turning_params_; }

    DiffusionParams GetDiffusionParams() const { return diffusion_params_; }

    GroundSensorParams GetGroundSensorParams() const { return ground_sensor_params_; }

    CommsParams GetCommsParams() const { return comms_params_; }

    BenchmarkAlgorithm::Params GetBenchmarkAlgorithmParams() const { return *(benchmark_algo_ptr_->GetParamsPtr()); }

    std::vector<Real> GetData() const;

    void UpdateAssumedSensorAcc(const std::unordered_map<std::string, Real> &updated_accuracies_map, const bool &initial = false) = delete;

    SensorDegradationFilter::Params GetSensorDegradationFilterParams() = delete;

    void ActivateDegradationFilter() = delete;

    void DeactivateDegradationFilter() = delete;

protected:
    std::shared_ptr<BenchmarkAlgorithm> benchmark_algo_ptr_;
};

#endif