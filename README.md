# highway-model-to-hgt-translation

This script generates an Hybrid Games with Triggers (HGT) [1] instance of Abstract Highway Traffic Model [2] for a specified number of lanes and cars. The output is intended to be used as input for the HGT model checker [3].

[1]  Qais Hamarneh and Maike Schwammberger: Trigger-Based Discretization of Hybrid Games for Autonomous Cyber-Physical Systems. (2025)

[2] Martin Hilscher et al: An Abstract Model for Proving Safety of Multi-lane Traffic Manoeuvres. (2011)

[3] Qais Hamarneh and Maike Schwammberger: HyTrig: A Model Checker for Bounded Hybrid Games. (2026) 

### How to use

This script generates an HGT instance of Abstract Highway Traffic Model
that can be used as input for the HGT model checker published on gitlab under:

    https://gitlab.com/hgt-mc-group/HGT-MC-project

The script should be saved in the /examples/scripts directory.

For using default values, run:

    py ./examples/scripts/highway_model_translation.py

For setting custom values in a dialog run:

    py ./examples/scripts/highway_model_translation.py -no-default

The script generates a HGT instance of the Abstract Highway Traffic Model and 
saves it to a JSON file in the examples/hgt directory as 

    highway_model_{NUM_LANES}-lanes-_{NUM_CARS}-cars-{identifier}.json

where {NUM_LANES} is the number of lanes, {NUM_CARS} is the number of cars and 
{identifier} is a six digit hash of the input values to identify the instance. 
The identifier for the default instance is 115873.

The output of this script can be used as input for the model checker.
However we aimed for the highway HGT file to parse successfully, we did not 
synthesize strategies for it.

