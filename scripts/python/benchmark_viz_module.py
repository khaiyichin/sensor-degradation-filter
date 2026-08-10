import numpy as np
import pandas as pd
import json
import os
from joblib import Parallel, delayed
import plotly.express as px
import plotly.graph_objects as go

import scripts.python.static_degradation_viz_module as sdvm

class BenchmarkStaticDegradationJsonData:
    """
    This class stores data for a given set of parameters for all trials and for all # of flawed robots. E.g., if an experiment
    is run for 25 trials with 1, 2, and 3 flawed robots (i.e., 3 * 25 = 75 .json files), a single instance of this class would
    store all 75 cases.

    Typically, the number of flawed robots for benchmark experiments is fixed at one level, so in the example above, only 25 trials are stored.
    This storage convention (of using flawed robots) is carried over from the regular static_degradation_viz_module classes for consistency.

    Note that benchmark robots carry no assumed accuracy and run no degradation filter, so every robot counts as flawed;
    `num_flawed_robots` is therefore always equal to `num_robots` here.
    """

    def __init__(self, data_folder: str, silent=True):
        self.first_pass = True
        self.silent = silent
        self.sim_type = ""
        self.num_correct_robots = []
        self.num_flawed_robots = []

        self.load_data(data_folder)

    def populate_common_data(self, json_dict):
        self.method = json_dict["method"]
        self.sim_type = json_dict["sim_type"]
        self.num_trials = json_dict["num_trials"]
        self.num_robots = json_dict["num_robots"]
        self.num_steps = json_dict["num_steps"]
        self.comms_period = json_dict["comms_period"]
        self.tfr = json_dict["tfr"]
        self.correct_sensor_acc_b = json_dict["correct_sensor_acc_b"]
        self.correct_sensor_acc_w = json_dict["correct_sensor_acc_w"]
        try:
            self.benchmark_specific_params = json_dict["benchmark_specific_params"]
        except Exception as e:
            self.benchmark_specific_params = None

        # Populate topology specific information
        if "static_topo" in self.sim_type:
            self.fully_connected = json_dict["fully_connected"]
            self.comms_range = None
            self.meas_period = None
            self.speed = None
            self.density = None
        elif "dynamic_topo" in self.sim_type:
            self.fully_connected = False
            self.comms_range = json_dict["comms_range"]
            self.meas_period = json_dict["meas_period"]
            self.speed = json_dict["speed"]
            self.density = np.round(json_dict["density"], 3)
        elif "real_robot" in self.sim_type:
            self.fully_connected = False
            self.comms_range = json_dict["comms_range"]
            self.meas_period = json_dict["meas_period"]
            self.speed = json_dict["speed"]
            self.density = np.round(json_dict["density"], 3)
        else:
            raise ValueError("Unknown sim_type detected: {0}".format(self.sim_type))

    def print_common_data(self):
        print("method", self.method)
        print("sim_type", self.sim_type)
        print("num_trials:", self.num_trials)
        print("num_robots:", self.num_robots)
        print("num_steps:", self.num_steps)
        print("comms_period:", self.comms_period)
        print("tfr:", self.tfr)
        print("correct_sensor_acc_b:", self.correct_sensor_acc_b)
        print("correct_sensor_acc_w:", self.correct_sensor_acc_w)
        print("fully_connected:", self.fully_connected)
        print("benchmark_specific_params:", self.benchmark_specific_params)
        print("comms_range:", self.comms_range)
        print("meas_period:", self.meas_period)
        print("speed:", self.speed)
        print("density:", self.density)

    def load_data(self, folder_path):
        """Load the JSON data from a given folder.

        Args:
            data_folder: Path to the folder containing all the JSON data files.
        """
        self.data = {}

        # Receive folder path
        for root, _, files in os.walk(folder_path):
            if not self.silent: print("In folder:", root)

            for f in files:

                if not f.endswith(".json"): continue # only parse JSON files

                # Load the JSON file
                with open(os.path.join(root, f), "r") as file:
                    if not self.silent: print("Loading", f)
                    json_dict = json.load(file)

                # Initialize data
                if self.first_pass or json_dict["num_robots"] not in self.data.keys():

                    # Populate common data
                    self.populate_common_data(json_dict)

                    # Set up data structure
                    self.num_flawed_robots.append(json_dict["num_robots"])
                    try: # DEV NOTE: temporary fix due to dynamic_topo not having this key; in the future this `num_correct_robots` key will be removed because it's inferred
                        self.num_correct_robots.append(json_dict["num_correct_robots"])
                    except Exception as e:
                        self.num_correct_robots.append(self.num_robots - self.num_flawed_robots[-1])

                    self.data[json_dict["num_robots"]] = np.empty(
                        (
                            self.num_trials,
                            self.num_robots,
                            self.num_steps + 1,
                            1 # last dimension is of size 1, for decision (a la valentini 2016)
                        )
                    )

                    self.first_pass = False

                # Decode json file into data
                self.data[json_dict["num_robots"]][json_dict["trial_ind"]] = \
                    self.decode_data_str(json_dict["data_str"])

        if not self.data: # no data populated
            raise Exception("No data populated, please check provided arguments.")

    def decode_data_str(self, data_str_vec):
        """Decodes the array of data string.

        Args:
            data_str_vec: List of lists of data string for all robots (across all time steps) in a single trial

        Returns:
            Numpy array of (informed_estimate, sensor_estimate) for all robots across all time steps (dim = num_robots * num_timesteps * 2)
        """
        # data_str_vec is a num_agents x num_steps list of lists
        return np.asarray(
            [
                [
                    [float(elem.split(",")[-1])] for elem in row # extract 1 value
                ] for row in data_str_vec
            ]
        ) # row = [rng_seed, current state, white quality estimate, black quality estimate, current opinion] a la valentini 2016

def extract_raw_data_to_dfs(
    json_data_obj: BenchmarkStaticDegradationJsonData,
):
    """Extract raw data into a list of Pandas DataFrames, each of which covers all trials for a single num_flawed_robots case.

    This is specifically when one desires to analyze the data at each time step.

    Returns:
        A list of DataFrames of the flattened opinion data contained within json_data_obj, one for each
        num_flawed_robots case.
    """

    def flatten_into_df(ndarr_data):

        # Extract the data for each trial into a single dictionary, then store into a list of dictionaries
        data_dict_per_trial_lst = [
            {"robot{0}".format(robot_ind): inner_arr for robot_ind, inner_arr in enumerate(arr)} for arr in ndarr_data # each dict has dim = (num_agents, num_steps+1)
        ] # dim = num_trials

        # Concatenate the trial and timestep indices into the list of dictionaries
        data_dict_per_trial_lst = [
            {
                **{
                    "trial_ind": np.repeat(trial_ind, json_data_obj.num_steps+1),
                    "step_ind": np.arange(json_data_obj.num_steps+1)
                },
                **data_dict_per_robot
            } for trial_ind, data_dict_per_robot in enumerate(data_dict_per_trial_lst)
        ]

        # Create DataFrames organized by trials; each trial is one DataFrame object
        trial_dfs = [
            pd.DataFrame(
                data_dict_per_robot
            )
            for data_dict_per_robot in data_dict_per_trial_lst
        ]

        return trial_dfs

    df_lst = []

    # Iterate through different cases of flawed robots
    for n, data_ndarr_per_num_flawed_robot in json_data_obj.data.items():

        # Extract the current parameters
        current_params_dict = {
            "method": [json_data_obj.method],
            "sim_type": [json_data_obj.sim_type],
            "num_trials": [json_data_obj.num_trials],
            "num_robots": [json_data_obj.num_robots],
            "num_steps": [json_data_obj.num_steps],
            "comms_period": [json_data_obj.comms_period],
            "tfr": [json_data_obj.tfr],
            "correct_sensor_acc_b": [json_data_obj.correct_sensor_acc_b],
            "correct_sensor_acc_w": [json_data_obj.correct_sensor_acc_w],
            "fully_connected": [json_data_obj.fully_connected],
            "comms_range": [json_data_obj.comms_range],
            "meas_period": [json_data_obj.meas_period],
            "speed": [json_data_obj.speed],
            "density": [json_data_obj.density],
            "benchmark_specific_params": [json_data_obj.benchmark_specific_params],
            "num_flawed_robots": [n],
        }
        current_params_df = pd.DataFrame(current_params_dict)
        repeated_current_params_df = current_params_df.loc[
            current_params_df.index.repeat(json_data_obj.num_trials * (json_data_obj.num_steps+1))
        ].reset_index(drop=True)

        # Flatten the data
        data_curves_ndarr = data_ndarr_per_num_flawed_robot[..., 0] # data_curves_ndarr has dim = (num_trials, num_agents, num_steps+1)

        data_trial_dfs = flatten_into_df(data_curves_ndarr)

        # Combine data for all trials of the current num_flawed_robots case into a single DataFrame, then store it into the main list of DataFrames
        df_lst.append(
            pd.concat([repeated_current_params_df, pd.concat(data_trial_dfs, axis=0, ignore_index=True)], axis=1)
        )

    return df_lst


def process_convergence_accuracy(
    json_data_obj: BenchmarkStaticDegradationJsonData,
    df: pd.DataFrame = pd.DataFrame(),
    threshold = 0.01,
):
    """Finds the point in time when convergence is achieved and its corresponding accuracy, then computing a performance score.

    This finds the convergence timestep (# of observations) for the informed estimates.
    If the returned value is equal to the number of observations, that means convergence was not achieved.
    At the time of convergence, the absoulte error is computed as the accuracy.
    Finally, the convergence timestep and accuracy is combined to compute a performance score.

    Args:
        json_data_obj: StaticDegradationJsonData that contains all the data intended for processing.
        df: pd.DataFrame to concatenate the processed data to.
        threshold: A float parametrizing the difference threshold.

    Returns:
        A pandas.DataFrame with the following columns:
            "method",
            "num_trials",
            "num_robots",
            "num_steps",
            "comms_period",
            "tfr",
            "fully_connected",
            "benchmark_specific_params",
            "num_flawed_robots",
            "conv_step_ind",
            "accuracies"
    """

    # json_data_obj.data is a dict with key=num_flawed_robots and value=np.ndarray with dim = (num_trials, num_robots, num_steps+1, 2)

    # Iterate through each case of # of flawed robots
    for n, data_ndarr_per_num_flawed_robot in json_data_obj.data.items():

        inf_est_curves_ndarr = data_ndarr_per_num_flawed_robot[..., 0] # inf_est_curves_ndarr has dim = (num_trials, num_agents, num_steps+1)

        # Detect convergence time
        conv_ind_lst = sdvm.detect_convergence(threshold, inf_est_curves_ndarr)

        # Compute accuracy
        acc_lst = sdvm.compute_accuracy(json_data_obj.tfr, inf_est_curves_ndarr, conv_ind_lst)

        data = {
            "method": [json_data_obj.method],
            "sim_type": [json_data_obj.sim_type],
            "num_trials": [json_data_obj.num_trials],
            "num_robots": [json_data_obj.num_robots],
            "num_steps": [json_data_obj.num_steps],
            "comms_period": [json_data_obj.comms_period],
            "tfr": [json_data_obj.tfr],
            "correct_sensor_acc_b": [json_data_obj.correct_sensor_acc_b],
            "correct_sensor_acc_w": [json_data_obj.correct_sensor_acc_w],
            "fully_connected": [json_data_obj.fully_connected],
            "comms_range": [json_data_obj.comms_range],
            "meas_period": [json_data_obj.meas_period],
            "speed": [json_data_obj.speed],
            "density": [json_data_obj.density],
            "benchmark_specific_params": [json_data_obj.benchmark_specific_params],
            "num_flawed_robots": [n],
            "conv_step_ind": [conv_ind_lst],
            "accuracies": [acc_lst]
        }

        df = pd.concat([df, pd.DataFrame(data)], ignore_index=True)

    return df

