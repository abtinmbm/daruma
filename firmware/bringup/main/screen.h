/*
 * What the bench program prints, and what it does with what is typed.
 */
#ifndef DARUMA_SCREEN_H
#define DARUMA_SCREEN_H

/* Call about every 10 ms, always from the same task. */
void screen_period(void);

void screen_help(void);

#endif /* DARUMA_SCREEN_H */
