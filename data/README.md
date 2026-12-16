# Data

## `emodnet_solent_dtm2024.csv.gz`

Bathymetry of the Solent, from Spithead to west of Cowes (50.74–50.84 N,
1.36–1.04 W), cut from the **EMODnet Digital Terrain Model 2024**:

> EMODnet Bathymetry Consortium (2024): EMODnet Digital Bathymetry (DTM 2024).
> https://doi.org/10.12770/cf51df64-56f9-4a99-b1aa-36b8d7b743a1

Downloaded from the EMODnet ERDDAP server (`bathymetry_dtm_2024`) with
`scripts/fetch_emodnet.py`, which recreates this file. EMODnet data may be used
and redistributed freely with attribution.

- Cells of 1/16 arc-minute: about 116 m north–south and 73 m east–west here.
- Heights in metres relative to Lowest Astronomical Tide (LAT), negative below
  it. Land has no value.
- Columns: `elevation` (mean of the soundings in the cell), `elevation_max`
  (the shallowest sounding, which the planner uses), `interpolation_flag`
  (1 where the cell has no soundings of its own and was filled from its
  neighbours; the planner treats it as no data).

EMODnet states that the grid **must not be used for navigation**. Here it only
drives a simulation.
