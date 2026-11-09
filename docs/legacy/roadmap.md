State ───────────► Artifact
Model ───────────► Node
Composition ─────► Flow

DOMAIN                      MODELING

Aircraft          ───────► AircraftState
                           AircraftDynamics

Air Corridor      ───────► CorridorState
                           CorridorModel

Lane              ───────► LaneState
                           LaneModel

Droneport         ───────► DroneportState
                           DroneportModel

Freight           ───────► FreightState
                           FreightProgressionModel

Mission           ───────► MissionState
                           MissionModel

Demand            ───────► DemandState
                           DemandModel

Airspace
Configuration     ───────► ConfigurationState
                           ConfigurationModel