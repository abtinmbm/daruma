/*
 * Everything that goes over the serial link once the robot is up: what happened, telemetry, and the commands
 * typed on the laptop. All of it from one task, so lines never mix.
 */
#ifndef DARUMA_LAPTOP_H
#define DARUMA_LAPTOP_H

/* Sends what is new and deals with what was typed. Call about every 10 ms, always from the same task. */
void laptop_period(void);

#endif /* DARUMA_LAPTOP_H */
