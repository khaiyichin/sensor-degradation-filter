#include "controllers/KheperaIVDiffusionMotionBenchmark.hpp"

KheperaIVDiffusionMotionBenchmark::KheperaIVDiffusionMotionBenchmark() : KheperaIVDiffusionMotion(),
                                                                         benchmark_algo_ptr_(NULL)
{
}

void KheperaIVDiffusionMotionBenchmark::Init(TConfigurationNode &xml_node)
{
    try
    {
        /* Get pointers to devices */
        try
        {
            ci_wheels_ptr_ = GetActuator<CCI_DifferentialSteeringActuator>("differential_steering");
            wheel_turning_params_.Init(GetNode(xml_node, "wheel_turning"));
            ci_rab_actuator_ptr_ = GetActuator<CCI_RangeAndBearingActuator>("range_and_bearing");
            ci_rab_sensor_ptr_ = GetSensor<CCI_RangeAndBearingSensor>("range_and_bearing");
            ci_ground_ptr_ = GetSensor<CCI_KheperaIVGroundSensor>("kheperaiv_ground");
            ci_proximity_ptr_ = GetSensor<CCI_KheperaIVProximitySensor>("kheperaiv_proximity");
            ci_leds_ptr_ = GetActuator<CCI_LEDsActuator>("leds");

            comms_params_.RABDataSize = ci_rab_actuator_ptr_->GetSize();
        }
        catch (CARGoSException &ex)
        {
            THROW_ARGOSEXCEPTION_NESTED("Error initializing the KheperaIV diffusion motion benchmark controller for robot \"" << GetId() << "\"", ex);
        }
    }
    catch (CARGoSException &ex)
    {
        THROW_ARGOSEXCEPTION_NESTED("Error initializing the controller for the Khepera IV", ex);
    }

    /*
     * Parse XML parameters
     */
    /* Diffusion algorithm */
    diffusion_params_.Init(GetNode(xml_node, "diffusion"));
    /* Wheel turning */
    wheel_turning_params_.Init(GetNode(xml_node, "wheel_turning"));

    // Populate robot parameters
    GetNodeAttribute(GetNode(xml_node, "ground_sensor"), "period_ticks", ground_sensor_params_.GroundMeasurementPeriodTicks);
    GetNodeAttribute(GetNode(xml_node, "ground_sensor"), "sensor_acc_b", ground_sensor_params_.ActualSensorAcc["b"]);
    GetNodeAttribute(GetNode(xml_node, "ground_sensor"), "sensor_acc_w", ground_sensor_params_.ActualSensorAcc["w"]);
    GetNodeAttribute(GetNode(xml_node, "ground_sensor"), "sim", ground_sensor_params_.IsSimulated);
    GetNodeAttribute(GetNode(xml_node, "ground_sensor"), "dynamic", ground_sensor_params_.IsDynamic);
    GetNodeAttribute(GetNode(xml_node, "ground_sensor"), "true_deg_drift_coeff", ground_sensor_params_.DegradationCoefficients["drift"]);
    GetNodeAttribute(GetNode(xml_node, "ground_sensor"), "true_deg_diffusion_coeff", ground_sensor_params_.DegradationCoefficients["diffusion"]);
    GetNodeAttributeOrDefault(GetNode(xml_node, "ground_sensor"), "lowest_degraded_acc_lvl", ground_sensor_params_.LowestDegradedAccuracyLevel, 0.5 + ZERO_APPROX);
    GetNodeAttribute(GetNode(xml_node, "comms"), "period_ticks", comms_params_.CommsPeriodTicks);

    ground_sensor_params_.InitialActualAcc = ground_sensor_params_.ActualSensorAcc; // keep a copy of the original

    if (ground_sensor_params_.LowestDegradedAccuracyLevel == 0.5)
    {
        ground_sensor_params_.LowestDegradedAccuracyLevel = 0.5 + ZERO_APPROX; // to prevent numerical issues
    }
    else if (ground_sensor_params_.LowestDegradedAccuracyLevel < 0.5)
    {
        LOGERR << "[WARN] Setting a true sensor accuracy bound lower than 0.5." << std::endl;
    }

    /* Create a random number generator. We use the 'argos' category so
       that creation, reset, seeding and cleanup are managed by ARGoS. */
    RNG_ptr_ = CRandom::CreateRNG("argos");

    // Initialize benchmark algorithm
    std::string algorithm_str;

    TConfigurationNode &benchmark_algorithm_node = GetNode(xml_node, "benchmark");

    GetNodeAttribute(benchmark_algorithm_node, "algorithm", algorithm_str);

    if (algorithm_str == "valentini_2016")
    {
        benchmark_algo_ptr_ =
            std::make_shared<BenchmarkValentini2016>(GetId(), RNG_ptr_);

        std::string exp_mean_duration, dis_mean_duration_factor, model;

        GetNodeAttribute(GetNode(benchmark_algorithm_node, "params"), "exploration_mean_duration_ticks", exp_mean_duration);
        GetNodeAttribute(GetNode(benchmark_algorithm_node, "params"), "dissemination_mean_duration_factor_ticks", dis_mean_duration_factor);
        GetNodeAttribute(GetNode(benchmark_algorithm_node, "params"), "model", model);

        *benchmark_algo_ptr_->GetParamsPtr() = {{"benchmark_algorithm", algorithm_str},
                                                {"exp_mean_duration", exp_mean_duration},
                                                {"dis_mean_duration_factor", dis_mean_duration_factor},
                                                {"model", model}};
    }
    else
    {
        THROW_ARGOSEXCEPTION("Unknown benchmark algorithm \"" << algorithm_str << "\" requested for robot \"" << GetId() << "\"; only \"valentini_2016\" is available.");
    }

    // Initialize the benchmark algorithm
    benchmark_algo_ptr_->Init();
}

void KheperaIVDiffusionMotionBenchmark::Reset()
{
    tick_counter_ = 0;

    benchmark_algo_ptr_->Reset();

    // Reset the actual ground sensor accuracies
    ground_sensor_params_.ActualSensorAcc = ground_sensor_params_.InitialActualAcc;
}

std::vector<Real> KheperaIVDiffusionMotionBenchmark::GetData() const
{
    return benchmark_algo_ptr_->GetData();
}

void KheperaIVDiffusionMotionBenchmark::ControlStep()
{
    ++tick_counter_;

    // Move robot
    SetWheelSpeedsFromVector(ComputeDiffusionVector());

    if (tick_counter_ % ground_sensor_params_.GroundMeasurementPeriodTicks == 0)
    {
        benchmark_algo_ptr_->PreObsControlStep(tick_counter_);

        benchmark_algo_ptr_->SetCurrentObservation(1 - ObserveTileColor()); // white = 0, black = 1

        benchmark_algo_ptr_->PostObsControlStep(tick_counter_);
    }

    // Communicate
    if (tick_counter_ % comms_params_.CommsPeriodTicks == 0)
    {
        benchmark_algo_ptr_->PreCommsControlStep(tick_counter_);
        // Extract data to transmit
        CByteArray data;

        benchmark_algo_ptr_->ExtractTXByteArray(data);

        // Resize data
        if (comms_params_.RABDataSize > data.Size())
        {
            data.Resize(comms_params_.RABDataSize);
        }
        else
        {
            THROW_ARGOSEXCEPTION("Allocated RAB data size is too small, please increase it.");
        }

        // Broadcast data
        ci_rab_actuator_ptr_->SetData(data);

        // Listen to neighbors, if any
        CCI_RangeAndBearingSensor::TReadings packets = ci_rab_sensor_ptr_->GetReadings();

        for (size_t i = 0; i < packets.size(); ++i)
        {
            benchmark_algo_ptr_->InsertRXByteArray(packets[i].Data);
        }

        benchmark_algo_ptr_->PostCommsControlStep(tick_counter_);
    }
}

REGISTER_CONTROLLER(KheperaIVDiffusionMotionBenchmark, "kheperaiv_diffusion_motion_benchmark_controller")