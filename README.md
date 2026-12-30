# Conflux

Conflux is a ROS 2 project for coordinating a fleet of simulated warehouse robots. One terminal dashboard shows where each rover is, what it’s working on, and how far it is from its next stop.

## Why I built it

I wanted a single interface where I could watch a whole swarm of robots work together. If a delivery is waiting, which rover should take it? If a rover can’t reach a charging dock, how do I make sure another robot can use it?

This is my first ROS 2 project. I’m using those questions to learn how to coordinate robots in C++, send navigation goals through Nav2, and keep track of what happens when a goal fails.

![Conflux dashboard showing five rovers and their pickup, delivery, and charging states](docs/fleet_monitor.png)

*The dashboard running with simulated ROS 2 messages. Follow task #3 from the queue to rover_01, two metres from pickup.*

## Try it

- [Run the scheduler tests](docs/guide.md#try-the-scheduler-from-a-fresh-clone) from a fresh clone with C++17. No ROS 2 installation needed.
- [Run the warehouse simulation](docs/guide.md#run-the-full-simulation-in-utm) with the companion message package and warehouse assets. I tested it on Ubuntu 24.04 in UTM.

[Code guide](docs/guide.md#code-guide) · [ROS 2 interfaces](docs/guide.md#ros-2-interfaces) · [Apache 2.0 license](LICENSE)
