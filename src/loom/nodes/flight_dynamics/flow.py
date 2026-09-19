def flight_dynamics(
    aircraft: tuple[Aircraft, ...],
    states: tuple[AircraftState, ...],
    pilots: Mapping[str, Pilot],
    delta_t: float,
) -> tuple[tuple[AircraftState, ...], tuple[FlightEvent, ...]]:

    observations = {
        state.aircraft_id: perceive(state, states)
        for state in states
    }

    commands = {
        aircraft_id: pilots[aircraft_id].act(
            observation,
            delta_t,
        )
        for aircraft_id, observation in observations.items()
    }

    trajectories = tuple(
        propagate(
            state=state,
            command=commands[state.aircraft_id],
            aircraft=find_aircraft(state.aircraft_id),
            delta_t=delta_t,
        )
        for state in states
    )

    next_states = tuple(
        apply_trajectory(state, trajectory)
        for state, trajectory in zip(states, trajectories)
    )

    events = detect_events(
        trajectories,
        delta_t,
    )

    return next_states, events
