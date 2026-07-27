# tarab instruments super simple delay PCB Hardware connections

# KNOBS

|panel label| position | description | pcb label | daisy pin index | daisy pin name |
|-------|----------|-------------|-----------|-----------|----------------|
|mix| top most, only knob in the row| mix for effect dry/wet |MIX1 |  A2| ADC_9
|time| middle row, left knob | delay time| TIME1 |  C8| CV_7
|fbk| middle row, right knob | feedback |FDBKK1 |  C9| CV_8
|verb| bottom row, left knob | reverb mix |RMIXK1 |  A3| ADC_10
|size| bottom row, middle knob | reverb size |RSIZE1 |  D9|  ADC_11
|lpf| bottom row, right knob | low-pass filter | FILTERK1 |  D8| ADC_12


# JACKS

|panel label| position | description | pcb label | daisy pin index | daisy pin name |
|-------|----------|-------------|-----------|-----------|----------------|
|clk_in| top row, jack 1 (L) | clock input | CLOCKIN1 |  B10| GATE_IN_1
|freeze_gate| top row, jack 2 (M) | freeze gate | FREEZE1 |  B9| GATE_IN_2
|lpf_cv| top row, jack 3 (R) | low-pass filter CV input | FILTERCV1 |  C2 | CV_4 
|time| middle row, jack 1 (L) | delay time CV input | TIMECV1 |  C5| CV_1
|fbk| middle row, jack 2 (LM) | feedback CV input | FBKCV1 |  C4| CV_2
|mix| middle row, jack 3 (M) | mix CV input | MIXCV1 |  C3| CV_3
|rmix| middle row, jack 4 (RM) | reverb mix CV input | RMIXCV1 |  c6| CV_5
|rsize| middle row, jack 5 (R) | reverb size CV input | RSIZECV1 |  c7| CV_6    
|inL| bottom row, jack 1 (L) | left audio input | INL1 |  B4| AUDIO_IN_L
|inR| bottom row, jack 2 (LM) | right audio input | INR1 |  B3| AUDIO_IN_R   
|clk_out| bottom row, jack 3 (M) | clock output | CLOCKOUT1 |  B5| GATE_OUT_1   
|outL| bottom row, jack 4 (RM) | left audio output | OUTL1 |  B2| AUDIO_OUT_L
|outR| bottom row, jack 5 (R) | right audio output | OUTR1 |  B1| AUDIO_OUT_R

# LEDS

|panel label| position | description | pcb label | daisy pin index | daisy pin name |
|-------|----------|-------------|-----------|-----------|----------------|
|time| top row, left LED | delay time LED | CLOCK| B7 | I2C1_SCL 
|freeze| top row, right LED | freeze LED | STATE| B8 | I2C1_SDA


# BUTTONS

|panel label| position | description | pcb label | daisy pin index | daisy pin name |
|-------|----------|-------------|-----------|-----------|----------------|
|a| top row, left button | freeze button | SW4| D10 | SPI_SCK
|b| top row, right button | spare button/reverse button | SW3 | D1 | SPI_NSS