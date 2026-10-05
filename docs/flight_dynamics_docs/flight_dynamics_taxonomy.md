# Flight Dynamics Taxonomy

This document fixes the vocabulary used by the first
`FlightDynamicsFlow` implementation.

  -------------------------------------------------------------------------------
  Term                     Meaning in Loom                Boundary
  ------------------------ ------------------------------ -----------------------
  **Aircraft**             Relatively stable physical     It is not the
                           description/identity of an     time-varying flight
                           aircraft, including physical   state and does not own
                           limits needed by propagation.  a pilot.

  **AircraftState**        Time-varying physical state of It is a snapshot, not a
                           one aircraft at a simulation   trajectory or policy.
                           instant, initially position    
                           and velocity plus              
                           identity/reference information 
                           required by the model.         

  **AircraftStates**       Immutable logical snapshot     All decisions in one
                           (X_t) containing the states of step observe the same
                           all aircraft participating in  snapshot.
                           a flight-dynamics step.        

  **Perception**           Transformation from the        It formulates what is
                           available global snapshot to   visible to a pilot; it
                           aircraft-specific              does not decide an
                           observations.                  action.

  **Observation**          Pilot-facing representation of V1: own state +
                           the state relevant to one      neighboring states
                           aircraft.                      within a selected
                                                          radius.

  **Neighbor**             Another aircraft included in   V1 should use a simple
                           an aircraft's observation      geometric radius; it is
                           according to the perception    not yet a sensor model.
                           rule.                          

  **Pilot**                Control policy that maps an    It does not propagate
                           observation to an              physics. It is not
                           action/control command.        owned by `Aircraft`.

  **Control**              Computational stage in which   Separates
                           pilot policies are evaluated.  decision-making from
                                                          physical propagation.

  **ControlCommand**       Explicit artifact representing V1: commanded
                           the action requested by a      acceleration. It is not
                           pilot.                         the resulting
                                                          acceleration unless the
                                                          physical model makes
                                                          them identical.

  **Kinematics**           Motion propagation from state  It does not choose
                           and control over `delta_t`,    objectives, leaders,
                           respecting the modeled         missions, or avoidance
                           physical limits.               strategies.

  **Trajectory**           Representation of an           It is not merely the
                           aircraft's evolution over the  global state at
                           current interval sufficient    (t+`\Delta `{=tex}t).
                           for final-state construction   
                           and supported event detection. 

  **Final State**          Transformation that            It preserves state
                           materializes                   fields outside
                           `AircraftState(t + delta_t)`   kinematics'
                           from the previous state and    responsibility.
                           propagation result.            

  **Event**                A fact detected as occurring   An event reports what
                           during the simulated interval. occurred; it is not a
                                                          control command.

  **Event Detection**      Evaluation of                  It must not alter the
                           trajectories/interactions to   pilot decision or
                           produce events.                mutate the final state.

  **delta_t**              Duration of the current        It is not the global
                           simulation step.               clock.

  **FlightDynamicsFlow**   Dataflow that advances the     It is not a mission or
                           flight state of all            airspace orchestration
                           participating aircraft by one  flow.
                           `delta_t` and reports events.  
  -------------------------------------------------------------------------------

## Pilot mental model

A useful conceptual analogy is:

``` text
Observation ──► Pilot ◄── Capabilities
                  │
                  ▼
                Action
```

This analogy may help future reasoning about increasingly capable
pilots, including rule-based, optimization-based, learned, or agentic
policies.

It is **not** an implementation requirement for a tool-calling or
foundation-model framework. V1 should implement only the policy
interface required by the current flight model.

## State, observation, and action

The three concepts must remain distinct:

\[ X_t `\xrightarrow{P_i}`{=tex} O_i(t) `\xrightarrow{\pi_i}`{=tex}
u_i(t) \]

-   `AircraftStates` is simulation state.
-   `Observation` is a view derived from that state.
-   `ControlCommand` is the pilot's chosen action.

This separation allows perception to evolve without coupling the pilot
to Loom's internal state representation.

## Singular and plural naming

Use singular names for per-aircraft domain values:

``` text
Aircraft
AircraftState
Observation
ControlCommand
Trajectory
FlightEvent
```

Use plural/container names at flow boundaries where the computation
concerns the traffic snapshot:

``` text
AircraftStates
Observations
ControlCommands
Trajectories
Events
```

Avoid encoding a particular container implementation (`list`, `dict`) in
the conceptual vocabulary.
