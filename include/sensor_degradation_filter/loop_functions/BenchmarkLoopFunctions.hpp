#ifndef BENCHMARK_LOOP_FUNCTIONS_HPP
#define BENCHMARK_LOOP_FUNCTIONS_HPP

#include <vector>

#include "SensorDegLoopFunctions.hpp"
#include "controllers/KheperaIVDiffusionMotionBenchmark.hpp"

struct BenchmarkExperimentParams : ExperimentParams
{
    std::unordered_map<std::string, std::string> BenchmarkSpecificParams;
};

class BenchmarkLoopFunctions : public SensorDegLoopFunctions
{
public:
    /**
     * @brief Default destructor
     *
     */
    virtual ~BenchmarkLoopFunctions() {}

    /**
     * @brief Initialize loop functions
     *
     * @param t_tree Pointer to the XML config node
     */
    virtual void Init(TConfigurationNode &t_tree);

    /**
     * @brief Reset loop functions (triggered by simulation reset)
     *
     */
    virtual void Reset();

    /**
     * @brief Setup experiment
     *
     */
    virtual void SetupExperiment();

    /**
     * @brief Execute post step activities
     *
     */
    virtual void PostStep();

    /**
     * @brief Execute post experiment activities
     *
     */
    virtual void PostExperiment();

    /**
     * @brief Write data to disk
     *
     */
    virtual void SaveData();

    /**
     * @brief Convert the data into a string so that it can be stored into JSON later
     *
     * @param data Vector of Real values
     * @return Data string
     */
    std::string ConvertDataToString(const std::vector<Real> &data) override;

protected:
    /**
     * @brief Initialize a new JSON object
     *
     */
    void InitializeJSON();

    BenchmarkExperimentParams benchmark_exp_params_;

    std::vector<std::string> robot_id_vec_;
};

#endif