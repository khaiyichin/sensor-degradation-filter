#include "loop_functions/BenchmarkLoopFunctions.hpp"

void BenchmarkLoopFunctions::Init(TConfigurationNode &t_tree)
{
    // Extract XML information
    try
    {
        // Call parent's Init
        CLoopFunctions::Init(t_tree);

        // Grab arena information
        TConfigurationNode &arena_tiles_node = GetNode(t_tree, "arena_tiles");

        // Grab verbosity level
        GetNodeAttribute(GetNode(t_tree, "verbosity"), "level", verbose_level_);

        // Get a pointer to the ARGoS floor entity (method provided by superclass)
        space_ptr_ = &GetSpace();
        floor_entity_ptr_ = &space_ptr_->GetFloorEntity();

        // Get the size of the arena (in units of tiles)
        UInt64 arena_x, arena_y;

        GetNodeAttribute(arena_tiles_node, "tile_count_x", arena_x);
        GetNodeAttribute(arena_tiles_node, "tile_count_y", arena_y);

        arena_tile_count_ = std::make_pair(arena_x, arena_y);

        // Get the limits of arena
        CRange<CVector3> lims = space_ptr_->GetArenaLimits();
        arena_lower_lim_ = std::make_pair(static_cast<Real>(lims.GetMin().GetX()),
                                          static_cast<Real>(lims.GetMin().GetY()));

        // Compute tile size
        CVector3 arena_size = space_ptr_->GetArenaSize();

        Real length_x = arena_size.GetX() / arena_x; // tile size in the x-direction
        Real length_y = arena_size.GetY() / arena_y; // tile size in the y-direction

        if (length_x != length_y)
        {
            LOGERR << "[WARNING] Tile sizes aren't square; implicitly making square tiles with an edge length that follows the provided x-axis dimension." << std::endl;
        }
        arena_tile_size_ = length_x;

        // Grab the constrained area to compute the true swarm density
        auto &box_map = space_ptr_->GetEntitiesByType("box");

        // Get constrained x length
        CBoxEntity &wall_west = *any_cast<CBoxEntity *>(box_map["wall_west"]);
        CBoxEntity &wall_east = *any_cast<CBoxEntity *>(box_map["wall_east"]);

        Real wall_west_thickness = wall_west.GetSize().GetX();
        Real wall_east_thickness = wall_east.GetSize().GetX();

        Real wall_west_pos_x = wall_west.GetEmbodiedEntity().GetOriginAnchor().Position.GetX();
        Real wall_east_pos_x = wall_east.GetEmbodiedEntity().GetOriginAnchor().Position.GetX();

        assert(abs(wall_west_pos_x) == abs(wall_east_pos_x));         // ensure that walls are evenly separated
        assert(abs(wall_west_thickness) == abs(wall_east_thickness)); // ensure that walls are equally thick

        // Get constrained y length
        CBoxEntity &wall_north = *any_cast<CBoxEntity *>(box_map["wall_north"]);
        CBoxEntity &wall_south = *any_cast<CBoxEntity *>(box_map["wall_south"]);

        Real wall_north_thickness = wall_north.GetSize().GetY();
        Real wall_south_thickness = wall_south.GetSize().GetY();

        Real wall_north_pos_y = wall_north.GetEmbodiedEntity().GetOriginAnchor().Position.GetY();
        Real wall_south_pos_y = wall_south.GetEmbodiedEntity().GetOriginAnchor().Position.GetY();

        assert(abs(wall_north_pos_y) == abs(wall_south_pos_y));         // ensure that walls are evenly separated
        assert(abs(wall_north_thickness) == abs(wall_south_thickness)); // ensure that walls are equally thick

        // Compute constrained arena area
        Real constrained_x_distance = (wall_east_pos_x - wall_west_pos_x) - wall_west_thickness;
        Real constrained_y_distance = (wall_north_pos_y - wall_south_pos_y) - wall_north_thickness;

        Real constrained_area = constrained_x_distance * constrained_y_distance;

        // Grab number of trials
        GetNodeAttribute(GetNode(t_tree, "num_trials"), "value", benchmark_exp_params_.NumTrials);

        // Grab target fill ratio
        GetNodeAttribute(GetNode(t_tree, "target_fill_ratio"), "value", benchmark_exp_params_.TargetFillRatio);

        // Grab random KheperaIV controller
        auto &kheperaiv_entities_map = space_ptr_->GetEntitiesByType("kheperaiv");
        CKheperaIVEntity &random_kheperaiv_entity = *any_cast<CKheperaIVEntity *>(kheperaiv_entities_map.begin()->second);
        KheperaIVDiffusionMotionBenchmark &diffusion_controller = dynamic_cast<KheperaIVDiffusionMotionBenchmark &>(random_kheperaiv_entity.GetControllableEntity().GetController());

        // Grab sensor accuracies
        benchmark_exp_params_.ActualSensorAcc = diffusion_controller.GetGroundSensorParams().ActualSensorAcc;

        // Grab robot speeds
        benchmark_exp_params_.RobotSpeed = diffusion_controller.GetWheelTurningParams().MaxSpeed;

        // Grab sensing and communications period
        benchmark_exp_params_.MeasurementPeriod = diffusion_controller.GetGroundSensorParams().GroundMeasurementPeriodTicks;
        benchmark_exp_params_.CommsPeriod = diffusion_controller.GetCommsParams().CommsPeriodTicks;

        // Grab ground sensor parameters
        benchmark_exp_params_.DynamicDegradation = diffusion_controller.GetGroundSensorParams().IsDynamic;
        benchmark_exp_params_.GroundSensorDriftCoeff = diffusion_controller.GetGroundSensorParams().DegradationCoefficients["drift"];
        benchmark_exp_params_.GroundSensorDiffusionCoeff = diffusion_controller.GetGroundSensorParams().DegradationCoefficients["diffusion"];
        benchmark_exp_params_.LowestDegradedAccuracyLevel = diffusion_controller.GetGroundSensorParams().LowestDegradedAccuracyLevel;
        benchmark_exp_params_.BenchmarkSpecificParams = diffusion_controller.GetBenchmarkAlgorithmParams();

        // Grab number of robots and communications range
        UInt64 size;
        Real range;

        CRABEquippedEntity &random_rab = random_kheperaiv_entity.GetRABEquippedEntity();
        size = kheperaiv_entities_map.size();
        range = random_rab.GetRange();

        benchmark_exp_params_.NumRobots = size;   // the number of range and bearing sensors is the same as the number of robots
        benchmark_exp_params_.CommsRange = range; // all the range and bearing sensors have the same range
        benchmark_exp_params_.Density = static_cast<Real>(benchmark_exp_params_.NumRobots) * M_PI * std::pow(benchmark_exp_params_.CommsRange, 2) /
                              constrained_area; // the density is the ratio of swarm communication area to total walkable area

        // Grab number of steps
        benchmark_exp_params_.NumSteps = GetSimulator().GetMaxSimulationClock();

        // Grab number of ticks in a second
        TConfigurationNode &framework_experiment_node = GetNode(GetNode(GetSimulator().GetConfigurationRoot(), "framework"), "experiment");
        GetNodeAttribute(framework_experiment_node, "ticks_per_second", ticks_per_sec_);

        // Grab position and orientation distribution if applicable
        TConfigurationNode &arena_node = GetNode(GetSimulator().GetConfigurationRoot(), "arena");

        try
        {
            // Check whether there are kheperaiv entities to distribute
            auto &distribute_node = GetNode(arena_node, "distribute");
            auto &entity_node = GetNode(distribute_node, "entity");

            // Set flag to re-distribute robot placement during reset
            benchmark_exp_params_.DistributeRobotPlacement = true;

            // Get position
            benchmark_exp_params_.PositionPlacementGeneratorPtr = std::shared_ptr<RealNumberGenerator>(CreateGenerator(GetNode(distribute_node, "position")));

            // Get orientation
            benchmark_exp_params_.OrientationPlacementGeneratorPtr = std::shared_ptr<RealNumberGenerator>(CreateGenerator(GetNode(distribute_node, "orientation")));

            // Get number of placement trials
            GetNodeAttribute(GetNode(distribute_node, "entity"), "max_trials", benchmark_exp_params_.MaxPlacementTrials);
        }
        catch (const std::exception &e)
        {
            // Do nothing, there's no robot pose to re-distribute when resetting later
        }

        // Grab save path
        GetNodeAttribute(GetNode(t_tree, "path"), "folder", benchmark_exp_params_.SaveFolder);

        // Check if folder exists
        if (!std::filesystem::exists(benchmark_exp_params_.SaveFolder))
        {
            THROW_ARGOSEXCEPTION("Save folder " + benchmark_exp_params_.SaveFolder + " doesn't exist.");
        }

        if (verbose_level_ == "full")
        {
            LOG << "[INFO] Verbose level = \"" << verbose_level_ << "\"" << std::endl;
            LOG << "[INFO] Specifying number of arena tiles = " << arena_x << "*" << arena_y << std::endl;
            LOG << "[INFO] Specifying number of robots = " << benchmark_exp_params_.NumRobots << std::endl;
            LOG << "[INFO] Specifying number of trials = " << benchmark_exp_params_.NumTrials << std::endl;
            LOG << "[INFO] Specifying number of simulation steps = " << benchmark_exp_params_.NumSteps << std::endl;
            LOG << "[INFO] Specifying target fill ratio = " << benchmark_exp_params_.TargetFillRatio << std::endl;
            LOG << "[INFO] Specifying actual accuracies (b,w) = " << benchmark_exp_params_.ActualSensorAcc["b"] << "," << benchmark_exp_params_.ActualSensorAcc["w"] << std::endl;
            LOG << "[INFO] Specifying communication range = " << benchmark_exp_params_.CommsRange << " m" << std::endl;
            LOG << "[INFO] Specifying communication period = " << benchmark_exp_params_.CommsPeriod << " ticks" << std::endl;
            LOG << "[INFO] Specifying measurement period = " << benchmark_exp_params_.MeasurementPeriod << " ticks" << std::endl;
            LOG << "[INFO] Specifying robot speed = " << benchmark_exp_params_.RobotSpeed << " cm/s" << std::endl;
            LOG << "[INFO] Computed swarm density = " << benchmark_exp_params_.Density << std::endl;
            LOG << "[INFO] Specifying output folder = \"" << benchmark_exp_params_.SaveFolder << "\"" << std::endl;
            LOG << "[INFO] Generated tile size = " << arena_tile_size_ << " m" << std::endl;
            LOG << "[INFO] Running trial 1" << std::endl;
        }
    }
    catch (CARGoSException &ex)
    {
        THROW_ARGOSEXCEPTION_NESTED("Error parsing loop functions!", ex);
    }

    // Store all the robot IDs
    kheperaiv_entities_map_ptr_ = std::make_shared<CSpace::TMapPerType>(space_ptr_->GetEntitiesByType("kheperaiv"));

    for (auto itr = kheperaiv_entities_map_ptr_->begin(); itr != kheperaiv_entities_map_ptr_->end(); ++itr)
    {
        robot_id_vec_.push_back(itr->first);
    }

    // Setup experiment
    SetupExperiment();
}

void BenchmarkLoopFunctions::Reset()
{
    SensorDegLoopFunctions::Reset();
}

void BenchmarkLoopFunctions::SetupExperiment()
{
    // Create new Arena object
    arena_ = Arena(arena_tile_count_, arena_lower_lim_, arena_tile_size_, benchmark_exp_params_.TargetFillRatio, GetSimulator().GetRandomSeed());

    id_data_str_map_ = RobotIdDataStrMap();

    InitializeJSON();

    // Collect data at the zero-th time step
    for (size_t i = 0; i < benchmark_exp_params_.NumRobots; ++i)
    {
        // Get reference to the robot's controller
        CKheperaIVEntity &kheperaiv_entity = *any_cast<CKheperaIVEntity *>(kheperaiv_entities_map_ptr_->at(robot_id_vec_[i]));
        KheperaIVDiffusionMotionBenchmark &controller = dynamic_cast<KheperaIVDiffusionMotionBenchmark &>(kheperaiv_entity.GetControllableEntity().GetController());

        // Set the robots' RNG seed (based on top-level seed + ID)
        controller.SetRNGSeed(GetSimulator().GetRandomSeed() + i);

        // Convert and store data string
        id_data_str_map_[kheperaiv_entity.GetId()].push_back(ConvertDataToString(controller.GetData()));
    }
}

void BenchmarkLoopFunctions::PostStep()
{
    // Grab data from each robot
    for (size_t i = 0; i < benchmark_exp_params_.NumRobots; ++i)
    {
        // Get reference to the robot's controller
        CKheperaIVEntity &kheperaiv_entity = *any_cast<CKheperaIVEntity *>(kheperaiv_entities_map_ptr_->at(robot_id_vec_[i]));
        KheperaIVDiffusionMotionBenchmark &controller = dynamic_cast<KheperaIVDiffusionMotionBenchmark &>(kheperaiv_entity.GetControllableEntity().GetController());

        // Convert and store data string
        id_data_str_map_[kheperaiv_entity.GetId()].push_back(ConvertDataToString(controller.GetData()));
    }
}

void BenchmarkLoopFunctions::PostExperiment()
{
    // Store new trial result
    std::vector<std::vector<std::string>> vec;
    vec.reserve(benchmark_exp_params_.NumRobots);

    for (auto itr = robot_id_vec_.begin(); itr != robot_id_vec_.end(); ++itr)
    {
        vec.push_back(id_data_str_map_.at(*itr)); // store the values from the map, which are vectors of strings
    }

    curr_json_["data_str"] = vec;

    json_data_vec_.push_back(curr_json_);

    // Determine whether to terminate simulation
    if (++curr_trial_ind_ % benchmark_exp_params_.NumTrials == 0) // all trials have completed
    {
        if (verbose_level_ == "full")
        {
            LOG << "[INFO] All trials completed." << std::endl;
        }

        SaveData();

        finished_ = true;
    }
    else // more trials required
    {
        // Repeat trial
        if (verbose_level_ == "full")
        {
            LOG << "[INFO] Running trial " << curr_trial_ind_ + 1 << std::endl;
        }
    }
}

void BenchmarkLoopFunctions::SaveData()
{
    // Write JSON files into folder
    std::string filepath_prefix = benchmark_exp_params_.SaveFolder + "/";

    // Create individual JSON files
    for (size_t i = 0; i < json_data_vec_.size(); ++i)
    {
        std::string filename = "benchmark_t" + std::to_string(i);

        filename = filepath_prefix + filename + ".json";

        // Export to single JSON file
        std::ofstream outfile(filename);

        outfile << std::setw(4) << (json_data_vec_[i]) << std::endl; // write pretty JSON

        outfile.close();
    }
}

void BenchmarkLoopFunctions::InitializeJSON()
{
    curr_json_ = ordered_json{};
    curr_json_["method"] = "benchmark";
    curr_json_["sim_type"] = benchmark_exp_params_.DynamicDegradation ? "dynamic_topo_dynamic_deg_1d" : "dynamic_topo_static_deg_1d";
    curr_json_["seed"] = GetSimulator().GetRandomSeed();
    curr_json_["num_robots"] = benchmark_exp_params_.NumRobots;
    curr_json_["num_trials"] = benchmark_exp_params_.NumTrials;
    curr_json_["num_steps"] = benchmark_exp_params_.NumSteps;

    if (benchmark_exp_params_.BenchmarkSpecificParams.find("None") != benchmark_exp_params_.BenchmarkSpecificParams.end())
    {
        curr_json_["benchmark_specific_params"] = "None";
    }
    else
    {
        curr_json_["benchmark_specific_params"] = benchmark_exp_params_.BenchmarkSpecificParams;
    }

    curr_json_["tfr"] = benchmark_exp_params_.TargetFillRatio;
    curr_json_["dynamic_degradation"] = benchmark_exp_params_.DynamicDegradation;
    curr_json_["true_drift_coeff"] = benchmark_exp_params_.GroundSensorDriftCoeff;
    curr_json_["true_diffusion_coeff"] = benchmark_exp_params_.GroundSensorDiffusionCoeff;
    curr_json_["lowest_degraded_acc_lvl"] = benchmark_exp_params_.LowestDegradedAccuracyLevel;
    curr_json_["correct_sensor_acc_b"] = benchmark_exp_params_.ActualSensorAcc["b"];
    curr_json_["correct_sensor_acc_w"] = benchmark_exp_params_.ActualSensorAcc["w"];
    curr_json_["comms_range"] = benchmark_exp_params_.CommsRange;
    curr_json_["comms_period"] = benchmark_exp_params_.CommsPeriod;
    curr_json_["meas_period"] = benchmark_exp_params_.MeasurementPeriod;
    curr_json_["speed"] = benchmark_exp_params_.RobotSpeed;
    curr_json_["density"] = benchmark_exp_params_.Density;
    curr_json_["trial_ind"] = curr_trial_ind_;
}

std::string BenchmarkLoopFunctions::ConvertDataToString(const std::vector<Real> &data)
{
    /* To preserve generality, the values are all considered as floating point numbers with 4 decimal places */
    std::stringstream ss;
    ss.precision(4);
    ss << std::fixed;

    for (auto itr = data.begin(); itr != data.end(); ++itr)
    {
        ss << *itr << ",";
    }

    return ss.str().substr(0, ss.str().size() - 1); // return without the last comma
}

REGISTER_LOOP_FUNCTIONS(BenchmarkLoopFunctions, "benchmark_loop_functions")