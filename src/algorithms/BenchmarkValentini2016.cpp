#include "algorithms/BenchmarkValentini2016.hpp"

BenchmarkValentini2016::BenchmarkValentini2016(const std::string &robot_id, argos::CRandom::CRNG *RNG_ptr) : BenchmarkAlgorithm(robot_id, RNG_ptr)
{
}

void BenchmarkValentini2016::Init()
{
    // Set current state
    current_state_ = RobotState::Exploration;

    // Set current opinion
    current_opinion_ = static_cast<ObservationType>(RNG_ptr_->Uniform(argos::CRange<unsigned int>(0, 2)));
    std::cout << "debug current_opinion" << static_cast<unsigned int>(current_opinion_);

    current_exploration_duration_limit_ =
        std::lround(RNG_ptr_->Exponential(std::stod(params_ptr_->at("exp_mean_duration"))));
}

void BenchmarkValentini2016::Reset()
{
    current_opinion_ = static_cast<ObservationType>(RNG_ptr_->Uniform(argos::CRange<unsigned int>(0, 2)));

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
        arr << static_cast<unsigned int>(current_opinion_);
    }
}

void BenchmarkValentini2016::InsertRXByteArray(argos::CByteArray &arr)
{
    if (communicate_)
    {
        // Clear the previously received neighbor values
        neighbor_vals_.clear();

        CommsPacket neighbor_val;

        arr >> neighbor_val.Id;
        arr >> neighbor_val.Opinion;

        neighbor_vals_.push_back(neighbor_val);
    }
}

void BenchmarkValentini2016::PostCommsControlStep(unsigned int tick_counter)
{
    // Receive the communicated values
    if (current_state_ == RobotState::Exploration && duration_tracker_ >= current_exploration_duration_limit_)
    {
        // Estimate opinion qualities
        EstimateOpinionQuality();

        // Update dissemination duration
        current_dissemination_duration_limit_ =
            std::lround(RNG_ptr_->Exponential(std::stod(params_ptr_->at("dis_mean_duration_factor"))) *
                        opinion_qualities_[static_cast<unsigned int>(current_opinion_)]);

        // Reset values
        current_state_ = RobotState::Dissemination;
        duration_tracker_ = 0;
        collected_observations_[static_cast<unsigned int>(ObservationType::White)] = 0;
        collected_observations_[static_cast<unsigned int>(ObservationType::Black)] = 0;
    }
    else if (current_state_ == RobotState::Dissemination && duration_tracker_ >= current_dissemination_duration_limit_)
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
    // else
    // {
    //     throw std::runtime_error("Shouldn't get here.");
    // }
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

            current_opinion_ = static_cast<ObservationType>(neighbor_vals_[index].Opinion);
        }
        else if ((*params_ptr_)["model"] == "majority")
        {
            // Find majority opinion
            int majority_tie_breaker = 0;

            for (size_t i = 0; i < num_neighbors; ++i)
            {
                if (neighbor_vals_[i].Opinion == static_cast<unsigned int>(ObservationType::White))
                {
                    --majority_tie_breaker;
                }
                else if (neighbor_vals_[i].Opinion == static_cast<unsigned int>(ObservationType::Black))
                {
                    ++majority_tie_breaker;
                }
            }

            if (majority_tie_breaker > 0)
            {
                current_opinion_ = ObservationType::Black;
            }
            else if (majority_tie_breaker < 0)
            {
                current_opinion_ = ObservationType::White;
            }
            else
            {
                // Pick opinion based on self estimated qualities
                bool choose_white_over_black = opinion_qualities_[static_cast<unsigned int>(ObservationType::White)] > opinion_qualities_[static_cast<unsigned int>(ObservationType::White)];

                current_opinion_ = choose_white_over_black ? ObservationType::White : ObservationType::Black;
            }
        }
        else
        {
            throw std::invalid_argument("[ERROR] Only model types of \"voter\" and \"majority\" are allowed.");
        }
    }
    else
    {
        // Pick opinion based on self estimated qualities
        bool choose_white_over_black = opinion_qualities_[static_cast<unsigned int>(ObservationType::White)] > opinion_qualities_[static_cast<unsigned int>(ObservationType::White)];

        current_opinion_ = choose_white_over_black ? ObservationType::White : ObservationType::Black;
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