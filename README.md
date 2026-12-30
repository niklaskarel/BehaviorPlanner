# BehaviorPlanner

BehaviorPlanner drives an autonomous baggage tractor across an airport apron, the area where aircraft are parked and
loaded. On the way, people cross the road, other vehicles stand in the lane and aircraft are pushed back from their
stands. Ten times per second, the planner checks the road ahead and decides whether the tractor keeps driving, yields,
waits or makes an emergency stop.

The tractor, its sensors and everything around it are simulated. The simulation is part of this repository, so a computer
with ROS 2 is enough to run the whole project.

![The tractor drives from the depot to an aircraft stand](docs/demo.gif)

The `full` scenario in RViz, six times faster than real time. Blue is the tractor, orange is a person, yellow are other
vehicles and white are aircraft. The green line is the route.

## Architecture

### The running system

The project consists of three ROS 2 nodes that exchange messages:

- **`planner_node`** makes the decisions. It plans the route once at the start. After that, it receives the position of
  the tractor and of all agents (people, other vehicles and aircraft) and answers with the speed at which the tractor
  should drive.
- **`simulator_node`** replaces the real tractor and its sensors. It moves the tractor as the planner tells it to and
  plays a scenario, for example a person who crosses the road.
- **`visualizer_node`** draws the scene and the current behavior in RViz, the viewer that comes with ROS 2.

```mermaid
flowchart LR
    simulator["simulator_node"]
    planner["planner_node"]
    visualizer["visualizer_node"]
    rviz(["RViz"])

    simulator -- "tractor and agents" --> planner
    planner -- "route and speed" --> simulator
    simulator -- "tractor and agents" --> visualizer
    planner -- "current behavior" --> visualizer
    visualizer -- "drawing" --> rviz
    planner -- "route" --> rviz
```

### The files

The code has two layers. The lower layer is the C++ library `planner_core` with three parts: `routing` finds the way,
`behavior` makes the decisions, and `simulation` moves the tractor and the agents. The upper layer, `ros`, contains the
three nodes. They pass the incoming messages to the library and publish its results.

An arrow means "uses":

```mermaid
flowchart TD
    subgraph ros
        PlannerNode
        SimulatorNode
        VisualizerNode
        Helpers["Conversions<br/>NodeHelpers"]
    end
    subgraph behavior
        BehaviorPlanner["BehaviorPlanner<br/>(behavior tree)"]
        Actions["Actions<br/>(the four behaviors)"]
        Situation["Situation<br/>(what is in the way)"]
    end
    subgraph simulation
        Simulator["Simulator<br/>(moves everything)"]
        Scenario["Scenario<br/>(roads and agents)"]
    end
    subgraph routing
        RoutePlanner["RoutePlanner<br/>(A* search)"]
        RoadGraph["RoadGraph<br/>(road network)"]
        Path["Path<br/>(the route)"]
    end

    PlannerNode --> BehaviorPlanner
    SimulatorNode --> Simulator
    VisualizerNode --> RoadGraph
    PlannerNode --> Helpers
    SimulatorNode --> Helpers
    VisualizerNode --> Helpers
    Helpers --> Scenario
    BehaviorPlanner --> Situation
    BehaviorPlanner --> Actions
    Actions --> Situation
    Situation --> Path
    Simulator --> Scenario
    Simulator --> Path
    Scenario --> RoutePlanner
    RoutePlanner --> RoadGraph
    RoadGraph --> Path
```

**The nodes, in `ros`**

| File | Purpose |
|---|---|
| `PlannerNode.cpp` | Runs the planner ten times per second and publishes the route, the speed and the current behavior. |
| `SimulatorNode.cpp` | Runs the simulation and publishes where the tractor and the agents are. |
| `VisualizerNode.cpp` | Draws the roads, the tractor, the agents and the current behavior. |
| `Conversions.h` | Translates ROS messages into the data types of the library and back. |
| `NodeHelpers.h` | Starts a node and loads its scenario. |

**The library, in `include/planner` and `src`**

A name without an extension stands for a header in `include/planner` and a source file in `src`.

| File | Purpose |
|---|---|
| `routing/RoadGraph` | The road network: junctions and the roads between them. |
| `routing/RoutePlanner` | Finds the shortest route through the road network. |
| `routing/Path` | The route as a line of points. Tells how far along the route a position is and how far beside it. |
| `behavior/World.h` | The input of the planner: the tractor and the agents around it. |
| `behavior/Situation` | Finds the nearest agent that the tractor has to give way to. |
| `behavior/BehaviorPlanner` | Contains the behavior tree and runs it once per cycle. |
| `behavior/Actions` | The four behaviors and how each one sets the speed. |
| `behavior/Decision.h` | The output of the planner: the chosen behavior and the speed. |
| `behavior/PlannerConfig.h` | All distances and limits. |
| `simulation/Scenario` | The roads of the airport apron and the agents of each scenario. |
| `simulation/Simulator` | Moves the tractor and the agents forward in time. |

**Messages, start-up, tests and build**

| File | Purpose |
|---|---|
| `msg/*.msg` | The messages of this project: `Agent`, `AgentArray` and `SpeedCommand`. |
| `launch/demo.launch.py` | Starts the three nodes and RViz. |
| `rviz/demo.rviz` | The view that RViz opens with. |
| `tests/RoutingTest.cpp` | Tests the road network and the route search. |
| `tests/BehaviorPlannerTest.cpp` | Tests the rules of the planner, one situation at a time. |
| `tests/ScenarioTest.cpp` | Drives every scenario from start to goal and checks for collisions. |
| `CMakeLists.txt` | Builds the library, the nodes and the tests. |
| `package.xml` | Describes the ROS 2 package and its dependencies. |
| `CMakePresets.json` | The build settings for Visual Studio. |

### Design patterns

- **Adapter.** The library works with its own data types, such as `WorldState` and `Decision`. The nodes adapt it to
  ROS 2, and dependencies go in one direction: the nodes use the library. The tests call the library directly, and a real
  vehicle can replace the simulator by using the same messages.
- **Publish and subscribe.** The nodes communicate through ROS 2 topics. A node only knows the messages it receives, so
  each node can be replaced on its own.
- **Behavior tree.** A state machine needs a transition for every change between two behaviors. In a behavior tree, the
  order of the branches is the priority, and a new behavior is one more branch. The tree is written as XML in
  `BehaviorPlanner.cpp` and run by the library BehaviorTree.CPP.
- **Template method.** The four behaviors are classes with the common base class `DrivingAction`. The base class does what
  the tree library requires to start, run and stop an action. Each behavior adds two functions: `decide()` returns the
  decision for this cycle, and `isFinished()` tells whether the behavior is complete.
- **Factory.** The XML refers to conditions and actions by name, and the factory of BehaviorTree.CPP creates the matching
  objects. `createScenario()` does the same for scenarios.
- **Dependency injection.** `BehaviorPlanner` receives the route and the configuration through its constructor. The tests
  use this to run it on a straight test road.
- **Pure functions.** The route search `findRoute()` and the assessment `assess()` calculate their result only from their
  arguments. The same input always gives the same result, which makes them easy to test.

## How the planner decides

At the start, the planner searches the road network for the shortest route to the goal with the A* algorithm
(`RoutePlanner.cpp`). While the tractor drives, it repeats three steps.

**1. Find what is in the way** (`Situation.cpp`). The planner looks at the next 25 metres of the route. The tractor has to
give way to

- anything that is in its lane,
- people within 4 metres of the route, unless they are walking away from it,
- aircraft within 40 metres of the route that are moving towards it.

If there is more than one, the nearest one counts.

**2. Choose a behavior** (`BehaviorPlanner.cpp`). A behavior tree goes through the possible behaviors, the most urgent one
first, and takes the first one that fits:

| Behavior | When it is chosen |
|---|---|
| Emergency stop | The obstacle is so close that normal braking is no longer enough. |
| Wait | A vehicle or an aircraft is in the way. |
| Yield | A person is in the way. |
| Follow the route | Nothing is in the way. |

**3. Set the speed** (`Actions.cpp`). The tractor gets the highest speed from which it can still brake comfortably and stop
before the obstacle or its goal. Only an emergency stop brakes harder.

Two of the rules need an explanation:

- **An emergency stop is always completed.** Waiting and yielding end as soon as the road is free. An emergency stop
  continues until the tractor stands still, even if the obstacle disappears. An obstacle that is not detected for a moment
  must not make the tractor accelerate again.
- **The tractor leaves the path of an aircraft instead of stopping in it.** If a pushback begins when the tractor is
  already too close to stop in front of it, the tractor keeps driving and clears the area.

All distances and limits are example values and can be changed in `PlannerConfig.h`.

## Build

You need the desktop installation of ROS 2 Jazzy and a C++17 compiler: GCC on Linux or Visual Studio 2022 on Windows. The
library for the behavior tree, BehaviorTree.CPP, is downloaded during the build if it is not installed.

Open a terminal in which ROS 2 is active, go to the project folder and run:

```
colcon build --merge-install
source install/setup.bash
```

On Windows, use the x64 Native Tools Command Prompt and run `call install\setup.bat` instead of the second line.

## Run

```
ros2 launch behavior_planner demo.launch.py
```

RViz opens and shows one drive from the depot to an aircraft stand. On the way, a person crosses the road, an aircraft is
pushed back and another vehicle blocks the lane for a while.

To see one situation at a time, add its name, for example `scenario:=pushback`:

| Scenario | What happens |
|---|---|
| `full` | The complete drive described above. This is the default. |
| `clear` | The road is free. An aircraft and another vehicle are parked beside it. |
| `crossing` | A person walks across the road. |
| `pushback` | An aircraft is pushed back across the road. |
| `blocked` | Another vehicle stands in the lane and leaves after a while. |
| `emergency` | A person runs onto the road right in front of the tractor. |

## Tests

```
colcon test --merge-install
colcon test-result --verbose
```

The tests cover the route search, the rules of the planner and complete drives through all scenarios. In every drive, the
tractor has to reach its goal without touching a person, a vehicle or an aircraft.
