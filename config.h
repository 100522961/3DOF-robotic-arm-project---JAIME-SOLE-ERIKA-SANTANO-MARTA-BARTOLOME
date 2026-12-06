/*
 * config.h - Settings shared by the whole project
 */
#ifndef CONFIG_H
#define CONFIG_H

#ifndef F_CPU                       // if the CPU frequency was not defined by the compiler...
#define F_CPU 16000000UL            // ...define it: the Arduino Mega runs at 16 MHz
#endif

#endif /* CONFIG_H */
