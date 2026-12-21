# Before publishing

- Review credits and license choice. No license has been added in this review copy.
- The supplied sketch named GPIO 18 for the servo; the supplied diagram connected its PWM input to GPIO 19. This copy changes the sketch constant to 19; the diagram and archived data are unchanged.
- In Wokwi, compile the review copy, wait for a steady plateau, then lower the setpoint. Check that the simulated servo horn moves when the cooling command and reported angle increase, and that the heater command falls. This was not run while packaging.
- If you want a fresh fault demo, record it separately from the archived clean run and label the injected bias and simulated trip/reset. Do not use the clean trace as evidence of physical reliability or fault-detection accuracy.
- Review the repository for personal data, credentials, unrelated files, and any third-party assets before setting it public.
