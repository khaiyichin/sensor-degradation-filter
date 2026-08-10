#ifndef BENCHMARK_VALENTINI_2016_HPP
#define BENCHMARK_VALENTINI_2016_HPP

#include <array>
#include <cmath>

#include "BenchmarkAlgorithm.hpp"

class BenchmarkValentini2016 : public BenchmarkAlgorithm
{
public:
    enum class RobotState
    {
        Exploration,
        Dissemination
    };

    enum class ObservationType
    {
        White = 0,
        Black = 1
    };

    struct CommsPacket
    {
        std::string Id;
        double Opinion;
    };

    BenchmarkValentini2016(const std::string &robot_id, argos::CRandom::CRNG *RNG_ptr);

    ~BenchmarkValentini2016() {}

    void Init();

    void Reset();

    virtual void PreObsControlStep(unsigned int tick_counter);

    virtual void PostObsControlStep(unsigned int tick_counter);

    virtual void PreCommsControlStep(unsigned int tick_counter);

    virtual void PostCommsControlStep(unsigned int tick_counter);

    virtual void ExtractTXByteArray(argos::CByteArray &arr);

    virtual void InsertRXByteArray(argos::CByteArray &arr);

    virtual std::vector<double> GetData();

protected:
    void EstimateOpinionQuality();

    void AdoptOpinion();

    double DiscretizeOpinion(double opinion);

    RobotState current_state_;

    double current_opinion_ = -1.0; // discretized fill ratio bin

    std::array<size_t, 2> collected_observations_{0, 0}; // {white, black}

    std::array<double, 2> opinion_qualities_{0.0, 0.0}; // {white, black}

    size_t current_exploration_duration_limit_ = 0;

    size_t current_dissemination_duration_limit_ = 0;

    size_t duration_tracker_ = 0;

    bool communicate_ = false;

    std::vector<CommsPacket> neighbor_vals_;
};

#endif