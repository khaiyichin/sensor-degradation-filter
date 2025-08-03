// Abstract class to provide base level functions for all kinds of methods
#ifndef BENCHMARK_ALGORITHM_HPP
#define BENCHMARK_ALGORITHM_HPP

#include <vector>
#include <unordered_map>
#include <memory>

#include <argos3/core/utility/datatypes/byte_array.h>
#include <argos3/core/utility/math/rng.h>

class BenchmarkAlgorithm
{
public:
    using Params = std::unordered_map<std::string, std::string>;

    BenchmarkAlgorithm(const std::string &robot_id, argos::CRandom::CRNG *RNG_ptr)
        : robot_id_(robot_id), RNG_ptr_(RNG_ptr), params_ptr_(std::make_shared<Params>()) {}

    virtual ~BenchmarkAlgorithm()
    {
        /*
            No need to delete the CRNG pointer, since it's created by the controller in a higher level, and will
            be cleaned up after this class is destroyed
        */
    };

    virtual void Init() = 0;

    virtual void Reset() = 0;

    virtual void PreObsControlStep(unsigned int tick_counter) = 0;

    virtual void PostObsControlStep(unsigned int tick_counter) = 0;

    virtual void PreCommsControlStep(unsigned int tick_counter) = 0;

    virtual void PostCommsControlStep(unsigned int tick_counter) = 0;

    virtual void SetCurrentObservation(unsigned int obs) { current_observation_ = obs; }

    /**
     * @brief Extract data from the CByteArray class to store
     * This method gives the subclasses the freedom to store the data
     * in whatever form they like (e.g., a derived member variable)
     *
     * If required, the params_ptr_ can be used by the base class
     * to obtain information
     *
     * @param arr
     */
    virtual void ExtractTXByteArray(argos::CByteArray &arr) = 0;

    virtual void InsertRXByteArray(argos::CByteArray &arr) = 0;

    virtual std::vector<double> GetData() = 0;

    virtual std::shared_ptr<Params> GetParamsPtr() const { return params_ptr_; }

protected:
    unsigned int current_observation_;

    std::shared_ptr<Params> params_ptr_;

    std::string robot_id_;

    argos::CRandom::CRNG *RNG_ptr_;
};

#endif