# rigidMBD-PVG32

Semi-recursive rigid multibody model of a 2-DOF hydraulic crane with a pressure-compensated valve model (PVG32) and effective bulk modulus models for aerated fluid.

Start with `run_PATU_model.m`.

## Data
`data/` contains measurements of the PATU crane for payloads of 95, 180 and 278 kg
(sampling time 1 ms; only the lift cylinder is actuated). The measurements are taken from:

S. M. Saeed, V. Zhidchenko, H. Handroos, "A Dataset from a Hydraulically Actuated Forestry
Crane for Data-Driven Stress Estimation (PATU655Stress)," Data in Brief, p. 112848, 2026.
https://doi.org/10.1016/j.dib.2026.112848

The files here are shortened to the time windows used in the model (95 and 278 kg: 4–50 s,
180 kg: 5–40 s).

## Citation
If you use this model, please cite:

Q. Khadim, A. Garcia-Agundez Blanco, A. Mikkola, M. R. Hansen, "A Novel Model for
Pressure-Compensated Valves Under Low-Pressure and Aerated Fluid Conditions: Experimental
Validation in a Forestry Crane," submitted to IEEE/ASME Transactions on Mechatronics
(under review).

If you use the data, please also cite the dataset above.
