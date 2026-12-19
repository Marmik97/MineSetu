# Guide for Beginners

This guide explains what the rover does in plain language, without assuming a background in robotics.

## What Is a Tracked Rover?

A tracked rover moves on two continuous rubber or metal belts, like a small tank or excavator, instead of four separate wheels. Spreading its weight over long tracks helps it cross loose gravel, small rocks, and uneven mine floors without getting stuck. To turn, it drives the left and right tracks at different speeds (called differential drive).

## What Are a Map and SLAM?

When the rover enters a dark tunnel, it does not have a floor plan ahead of time. It carries a spinning laser scanner (called a 2D LiDAR) that measures the distance to walls all around it, hundreds of times per second.

Think of walking through a dark hallway with a flashlight and sketching the walls on graph paper as you go. Every few steps, you compare what you see now with your sketch so you know both where the walls are and where you are standing. In robotics, doing both at the same time is called SLAM (Simultaneous Localization and Mapping).

The map is stored as a grid of tiny squares (each 5 cm wide):
- White squares are open floor where the rover can drive.
- Black squares are walls or obstacles.
- Grey squares are areas the rover has not seen yet.

## What Is Frontier Exploration?

Nobody drives the rover with a joystick during an exploration mission. Instead, the rover looks at its own map and finds the boundary between known open floor (white) and unseen tunnel (grey). That boundary is called a frontier.

It is like exploring a maze on paper: you pick the nearest doorway that leads into an unmapped room, drive there, let your laser scanner fill in the map, and then pick the next doorway. Once no reachable frontiers remain, the rover drives back to the spot where it started.

## What Is the Cliff Guard?

A 2D laser scanner only looks straight out at waist height, so it cannot see a hole or drop-off in the floor. To catch pits, the rover carries two downward-angled distance sensors (time-of-flight sensors) pointed at the floor just ahead of the tracks. If the floor suddenly drops away, the rover marks that spot as blocked on its map and stops before it can fall in.

## What Do the Gas Sensors Do?

After a blast, mine air can contain dangerous gases such as methane (CH4, which can explode), carbon monoxide (CO, which is toxic), hydrogen sulfide (H2S, toxic), or too little oxygen (O2). The rover carries simulated electronic "noses" for these gases plus a temperature sensor.

Think of these sensors like a smoke detector rather than a laboratory instrument. They raise early warning flags ("screening flags") when a gas level looks abnormal, and they colour-code those warnings onto the 2D map so people outside know which part of the tunnel is unsafe.
