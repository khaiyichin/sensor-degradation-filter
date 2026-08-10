#include "algorithms/BenchmarkValentini2016.hpp"

BenchmarkValentini2016::BenchmarkValentini2016(const std::string &robot_id, argos::CRandom::CRNG *RNG_ptr) : BenchmarkAlgorithm(robot_id, RNG_ptr)
{
}

void BenchmarkValentini2016::Init()
{
    // Validate the requested opinion adoption model here so that a misconfiguration surfaces before the
    // experiment starts; the model is only consulted in AdoptOpinion, which is skipped entirely whenever a
    // robot hasn't heard from any neighbor
    const std::string &model = params_ptr_->at("model");

    if (model == "majority")
    {
        throw std::invalid_argument("The \"majority\" model is not implemented for the fill ratio opinions used by this adaptation; only \"voter\" is allowed.");
    }
    else if (model != "voter")
    {
        throw std::invalid_argument("Unknown model requested for the Valentini 2016 benchmark; only \"voter\" is allowed.");
    }

    // Set current state
    current_state_ = RobotState::Exploration;

    // Initialize opinion based on robot ID to ensure diversity (this assumes that there are 10 bins and the number of robots is a multiple of 10)
    std::string id_digit;

    for (char ch : robot_id_)
    {
        if (std::isdigit(ch))
        {
            id_digit += ch;
        }
    }

    // Distribute initial opinion to be split into 10 bins OR Split the initial opinion to pick between 0.55 and 0.95
    current_opinion_ = (std::stoi(id_digit) % 10) * 0.1 + 0.05;
    // current_opinion_ = (std::stoi(id_digit) % 2) * 0.4 + 0.55;

    current_exploration_duration_limit_ =
        std::lround(RNG_ptr_->Exponential(std::stod(params_ptr_->at("exp_mean_duration"))));
}

void BenchmarkValentini2016::Reset()
{
    // Initialize opinion based on robot ID to ensure diversity (this assumes that there are 10 bins and the number of robots is a multiple of 10)
    std::string id_digit;

    for (char ch : robot_id_)
    {
        if (std::isdigit(ch))
        {
            id_digit += ch;
        }
    }

    // Distribute initial opinion to be split into 10 bins
    current_opinion_ = (std::stoi(id_digit) % 10) * 0.1 + 0.05;

    collected_observations_[static_cast<unsigned int>(ObservationType::Black)] = 0;
    collected_observations_[static_cast<unsigned int>(ObservationType::White)] = 0;

    opinion_qualities_[static_cast<unsigned int>(ObservationType::Black)] = 0.0;
    opinion_qualities_[static_cast<unsigned int>(ObservationType::White)] = 0.0;

    duration_tracker_ = 0;
}

void BenchmarkValentini2016::PreObsControlStep(unsigned int tick_counter)
{
    // Do nothing
}

void BenchmarkValentini2016::EstimateOpinionQuality()
{
    opinion_qualities_[static_cast<unsigned int>(ObservationType::White)] =
        static_cast<double>(collected_observations_[static_cast<unsigned int>(ObservationType::White)]) / static_cast<double>(current_exploration_duration_limit_);

    opinion_qualities_[static_cast<unsigned int>(ObservationType::Black)] =
        static_cast<double>(collected_observations_[static_cast<unsigned int>(ObservationType::Black)]) / static_cast<double>(current_exploration_duration_limit_);
}

void BenchmarkValentini2016::PostObsControlStep(unsigned int tick_counter)
{
    // Check robot state and act accordingly
    if (current_state_ == RobotState::Exploration && duration_tracker_ < current_exploration_duration_limit_)
    {
        ++duration_tracker_;

        // Store the observation
        ++collected_observations_[current_observation_];

        // Resetting happens in post comms (last method in the control step)
    }
    else if (current_state_ == RobotState::Dissemination && duration_tracker_ < current_dissemination_duration_limit_)
    {
        ++duration_tracker_;

        // Communicate current opinion
        communicate_ = true;
    }
    // else
    // {
    //     throw std::invalid_argument("Unknown robot state");
    // }
}

void BenchmarkValentini2016::PreCommsControlStep(unsigned int tick_counter)
{
    // Do nothing; transmission data is done by ExtractTXByteArray
}

void BenchmarkValentini2016::ExtractTXByteArray(argos::CByteArray &arr)
{
    if (communicate_)
    {
        arr << robot_id_;
        arr << current_opinion_;
    }
}

void BenchmarkValentini2016::InsertRXByteArray(argos::CByteArray &arr)
{
    if (communicate_)
    {
        CommsPacket neighbor_val;

        arr >> neighbor_val.Id;
        arr >> neighbor_val.Opinion;

        neighbor_vals_.push_back(neighbor_val);
    }
}

void BenchmarkValentini2016::PostCommsControlStep(unsigned int tick_counter)
{
    // Modify state
    if (current_state_ == RobotState::Exploration && duration_tracker_ >= current_exploration_duration_limit_) // enter the dissemination phase
    {
        // Estimate opinion qualities
        EstimateOpinionQuality();

        // Update dissemination duration
        if (DiscretizeOpinion(opinion_qualities_[static_cast<size_t>(ObservationType::Black)]) == current_opinion_)
        {
            current_dissemination_duration_limit_ = std::lround(RNG_ptr_->Exponential(std::stod(params_ptr_->at("dis_mean_duration_factor"))));
        }
        else // not the preferred opinion
        {
            current_dissemination_duration_limit_ = std::lround(RNG_ptr_->Exponential(std::stod(params_ptr_->at("dis_mean_duration_factor"))) * 0.1);
        }

        // Reset values
        current_state_ = RobotState::Dissemination;
        duration_tracker_ = 0;
        collected_observations_[static_cast<unsigned int>(ObservationType::White)] = 0;
        collected_observations_[static_cast<unsigned int>(ObservationType::Black)] = 0;
    }
    else if (current_state_ == RobotState::Dissemination && duration_tracker_ >= current_dissemination_duration_limit_) // enter the exploration phase 
    {
        // Adopt opinion
        AdoptOpinion();

        // Update exploration duration
        current_exploration_duration_limit_ =
            std::lround(std::max(RNG_ptr_->Exponential(std::stod(params_ptr_->at("exp_mean_duration"))), 1.0));

        // Reset values
        current_state_ = RobotState::Exploration;
        duration_tracker_ = 0;
    }
    neighbor_vals_.clear();
}

double BenchmarkValentini2016::DiscretizeOpinion(double opinion)
{
    // Separate continuous opinions into 10 bins
    if (opinion < 0.1)
    {
        return 0.05; // Bin 1
    }
    else if (opinion < 0.2)
    {
        return 0.15; // Bin 2
    }
    else if (opinion < 0.3)
    {
        return 0.25; // Bin 3
    }
    else if (opinion < 0.4)
    {
        return 0.35; // Bin 4
    }
    else if (opinion < 0.5)
    {
        return 0.45; // Bin 5
    }
    else if (opinion < 0.6)
    {
        return 0.55; // Bin 6
    }
    else if (opinion < 0.7)
    {
        return 0.65; // Bin 7
    }
    else if (opinion < 0.8)
    {
        return 0.75; // Bin 8
    }
    else if (opinion < 0.9)
    {
        return 0.85; // Bin 9
    }
    else
    {
        return 0.95; // Bin 10
    }
}

void BenchmarkValentini2016::AdoptOpinion()
{
    // Check how many neighbors we have heard from
    unsigned int num_neighbors = static_cast<unsigned int>(neighbor_vals_.size());

    if (num_neighbors > 0)
    {
        if ((*params_ptr_)["model"] == "voter")
        {
            /* Adopt opinion a la Voter model */

            // Pick random neighbor to adopt opinion
            unsigned int index = RNG_ptr_->Uniform(argos::CRange<unsigned int>(0, num_neighbors)); // upper bound exclusive

            current_opinion_ = neighbor_vals_[index].Opinion;
        }
        else
        {
            throw std::invalid_argument("Unknown model requested for the Valentini 2016 benchmark; only \"voter\" is allowed.");
        }
    }
    else
    {
        // Fall back on the self-estimated preferred fill ratio
        current_opinion_ = DiscretizeOpinion(opinion_qualities_[static_cast<unsigned int>(ObservationType::Black)]);
    }
}

std::vector<double> BenchmarkValentini2016::GetData()
{
    return {static_cast<double>(RNG_ptr_->GetSeed()),
            static_cast<double>(current_state_),
            opinion_qualities_[static_cast<unsigned int>(ObservationType::White)],
            opinion_qualities_[static_cast<unsigned int>(ObservationType::Black)],
            static_cast<double>(current_opinion_)};
}