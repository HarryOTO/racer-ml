# racer-ml
Neurolearning to optimize a racecar's trajectory.
This C#/.NET project uses a custom Neural Network class and a custom evolution algorithm to optimize a machine-learning racer based on a semi-simple car physics model (Acceleration, Deceleration, Rolling Drag, Air Drag, and Grip simulated). 

Each neural network is 6-6-2, meaning each has 6 input neurons, 6 hidden neurons (only 1 layer), and 2 output neurons.

The 6 inputs:
- Speed (divided by max speed, so -1 to 1)
- Distance Sensor at 5 Different Angles (-60, -30, 0, 30, and 60 degrees from car's heading) divided by the max sensor range of 200 px (to simulate a real range sensor's maximum accurate range)
<img width="310" height="236" alt="image" src="https://github.com/user-attachments/assets/0e20afa4-cf8f-47b7-a627-dd48147f69be" />

It then uses a weight-bias system with a tanh function to smooth non-linear systems to determine the values of 6 hidden nodes/neurons. For each hidden neuron, there are a separate set of weights (multiply) and biases (add) for each input neuron, which are then summed to determine the value of the hidden neuron.

The same system is then used to determine each of the two outputs, which are throttle and steer.
Throttle: -1 represents full braking (or reverse), whereas 1 represents max acceleration (currently 300 px/s^2)
Steer: -1 represents full left steer, 1 represents full right steer

There are multiple toggleable modes:
X - Autopilot (Uses a simple baseline model, only works for simple tracks and is unoptimized based on my best guesses)
K - Replay (Shows the best driver of the current generation for you to race against)
P - Simulation (Shows all drivers from current generation, color-coded by performance [blue is best, orange/red is worst])

Here you can see me racing a generation of neural networks after 20 epochs (generations), where I (the purple car), crash around turns 4/5.
<img width="1004" height="746" alt="racing-against-20th-gen" src="https://github.com/user-attachments/assets/0180b951-79c3-4c37-8cf3-8e73db52c4c8" />

This is the state of simulation after 100 epochs/generations.
<img width="1004" height="746" alt="racing-100th-gen" src="https://github.com/user-attachments/assets/964e8fc0-5daa-4df9-abbb-2b4403431cb3" />

By training on a complicated track like this, the racers preserve skill on different tracks as well. (This is the same generation from above with the same weights on an oval track)
<img width="1004" height="746" alt="100th-gen-on-oval" src="https://github.com/user-attachments/assets/82e891d7-1a91-4983-ac52-16f5e8e572b8" />

Currently implemented tracks:
Oval: 
<img width="440" height="269" alt="image" src="https://github.com/user-attachments/assets/ce8e7d29-a337-436a-b445-bbbaebef539b" />
Reverse Oval: 
<img width="452" height="272" alt="image" src="https://github.com/user-attachments/assets/9c56044f-9967-4f2d-b9c9-f6f8fa890dc7" />
Figure Eight: 
<img width="278" height="256" alt="image" src="https://github.com/user-attachments/assets/43441048-ad1a-43db-86ab-e7b3d3cae014" />
Star: 
<img width="323" height="288" alt="image" src="https://github.com/user-attachments/assets/ccd270ef-344c-4a5e-b51a-e8b4468f89ef" />
Wobble: 
<img width="379" height="359" alt="image" src="https://github.com/user-attachments/assets/0df655b2-3a0c-4ab9-93f1-924dbcdcc5d2" />
Grand Prix: 
<img width="470" height="335" alt="image" src="https://github.com/user-attachments/assets/34b3c843-5365-4d51-a620-7183ec2d2e51" />
