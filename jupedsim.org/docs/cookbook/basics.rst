======
Basics
======

These recipes cover what every simulation needs: setting it up, running it for a given time, receiving its log messages and handling its errors.
One more shows how to try several continuations of the same state.
Each recipe shows the complete script.

Run a minimal simulation
========================

The smallest complete simulation has a room, an exit, a route to the exit and some agents.
It runs until every agent has left and writes the trajectories to an HDF5 file:

.. literalinclude:: basics/minimal_simulation.py
    :language: python
    :start-at: import

The 20 agents have left the room after about 9 s.
Every other recipe changes one thing in this script.

Full script: :download:`minimal_simulation.py <basics/minimal_simulation.py>`

Set the time step and the output rate, and stop after a fixed time
==================================================================

``dt`` is the length of one iteration in seconds; keep its default of 0.01 s unless you have a reason to change it.
``every_nth_frame`` of :class:`~jupedsim.Hdf5TrajectoryWriter` writes only every n-th iteration, which keeps trajectory files small.
The loop stops after a fixed simulated time instead of waiting for all agents to leave:

.. literalinclude:: basics/time_and_output.py
    :language: python
    :start-at: import

The run stops at 5 s after 500 iterations, with all 4 agents still in the room.
With ``every_nth_frame=10`` the file holds 10 frames per simulated second.

Full script: :download:`time_and_output.py <basics/time_and_output.py>`

Try several continuations of one state
======================================

:meth:`~jupedsim.Simulation.fork` copies a running simulation.
The copy goes on exactly as the original would, and nothing that is changed in one of them affects the other.
That answers questions of the form *What if ...?* without simulating the common beginning again.
It also keeps a state to go back to, for example shortly before a problem you want to look at.

Here 60 agents walk to two exits for 3 s.
Then one fork goes on as planned, while in the other one the west exit is blocked and its agents turn around:

.. literalinclude:: basics/fork.py
    :language: python
    :start-after: # [recipe-start]
    :end-before: # [recipe-end]

The last agent leaves after 12.6 s as planned, and after 17.4 s if the exit is blocked.

Agents, targets and routes have the same ids and names in the fork.
Handles belong to one simulation, so look them up in the fork, by name as above or by id: ``blocked.agent(agent.id)``.
Regions and locations work in both.
A trajectory writer stays with the original.
To write what a fork does, call the methods of a new writer yourself: ``begin_writing(fork)`` once, and ``write_iteration_state(fork)`` then and after every iteration.

Full script: :download:`fork.py <basics/fork.py>`

Receive log messages
====================

The simulator core of *JuPedSim* reports debug, info, warning and error messages through callbacks.
Here they go to Python's :mod:`logging` module, so they appear with the rest of your program's output and you can filter them by level:

.. literalinclude:: basics/log_messages.py
    :language: python
    :start-at: import

Full script: :download:`log_messages.py <basics/log_messages.py>`

Catch errors
============

Invalid input raises a :class:`~jupedsim.SimulationError` with a message that says what is wrong: an agent too close to a wall, a location outside its region or a parameter out of range:

.. literalinclude:: basics/errors.py
    :language: python
    :start-at: import

A failed :meth:`~jupedsim.Simulation.add_agent` leaves the simulation unchanged: after the four errors, the simulation holds 0 agents.

Full script: :download:`errors.py <basics/errors.py>`
