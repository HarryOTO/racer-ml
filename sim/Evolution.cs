using System.Text;

namespace RacerML.Sim;

public record Individual (float[] weights, float fitness, int generationID, int individualID);
class Evolution
{
    private const int _numInputs = 6;
    private const int _numHidden = 6;
    private const int _numOutputs = 2;

    private const float _mutation = 0.1f;
    private const int _population = 25;
    private const float _rayRange = 200f;
    private float[] _rayAngles = [-60f, -30f, 0f, 30f, 60f];

    public const int LapsToTrain = 1;
    private const float _MaxTime = 15.0f * LapsToTrain;


    private Random rand = new Random();
    private NeuralNetwork net = new NeuralNetwork(_numInputs, _numHidden, _numOutputs);
    private static int numWeights = NeuralNetwork.CountWeights(_numInputs, _numHidden, _numOutputs);

    private float[][] weights = new float[_population][];
    private float[] fitnesses = new float[_population];

    private Individual[] individuals = new Individual[_population];

    private float dt;
    private Track track;
    public int generationCount;
    private int individualCount;

    public Evolution(Track track, float dt)
    {
        generationCount = 0;
        individualCount = 0;
        this.dt = dt;
        this.track = track;
        for (int i = 0; i < _population; i++) weights[i] = GenerateRandomWeights();
    }

    public int getPopulation()
    {
        return _population;
    }

    /// <summary>
    /// Evaluates entire population and sorts by fitness
    /// </summary>
    public void evaluateGen(bool reset = false)
    {
        if (reset) individualCount -= _population;
        // runs entire population and assigns fitnesses
        for (int i = 0; i < _population; i++)
        {
            net.SetWeights(weights[i]);
            fitnesses[i] = Evaluate(net);
        }

        Array.Sort(fitnesses, weights); // Sorts 2D weights by the 1D fitness array
        Array.Reverse(fitnesses);
        Array.Reverse(weights);

        for (int i = 0; i < _population; i++)
        {
            individuals[i] = new Individual(weights[i], fitnesses[i], generationCount, individualCount++);
        }
        
        Console.WriteLine("Generation " + generationCount + " evaluated");
    }

    public void newGen()
    {
        generationCount++;
        // for (int i = 0; i < (_population/10); i++) weights[i] = individuals[i].weights;
        // for (int i = (_population/10); i < _population; i++)
        weights[0] = individuals[0].weights; // The best is always reproduced
        for (int i = 1; i < _population; i++)
        {
            int survivor = (int)(MathF.Pow(rand.NextSingle(), 2) * _population);
            // At max, mutate by 50%
            weights[i] = GenerateMutatedWeights(individuals[survivor].weights, float.Clamp(i*0.35f/_population, 0, 0.3f));
            // weights[i] = GenerateMutatedWeights(individuals[survivor].weights, 0.1f);
        }
    }

    public void saveFittest() {
        SaveIndividual(getIndividualByFittest(1));
    }

    public void changeTrack(Track newTrack)
    {
        track = newTrack;
    }

    /// <summary>
    /// Gets the individual at the requested fitness ranking. Used for propagation of survivors.
    /// </summary>
    /// <param name="fitnessRank">Fitness rank from 1 (fittest) to _population (least fit)</param>
    /// <returns></returns>
    /// <exception cref="ArgumentException"></exception>
    public Individual getIndividualByFittest(int fitnessRank)
    {
        if (fitnessRank < 1 || fitnessRank > _population)
            throw new ArgumentException("Fitness rank " + fitnessRank + " not within population");
        return individuals[fitnessRank - 1];
    }

    private float Evaluate(NeuralNetwork controller)
    {
        Car car = new Car(track.StartPosition, track.StartHeading);
        float time = 0.0f;
        while (!car.Crashed && car.Progress < LapsToTrain * track.TotalLength && time < _MaxTime)
        {
            float[] inputs = new float[_numInputs];
            inputs[0] = car.Speed / Car.MaxSpeed;
            // inputs[1] = car.Progress / track.TotalLength % 1;
            for (int i = 0; i < _rayAngles.Length; i++)
            {
                float dist = track.CastRay(car.Position, car.Heading + _rayAngles[i] * MathF.PI / 180f, _rayRange);
                inputs[inputs.Length-i-1] = dist / _rayRange;
            }

            float[] outputs = controller.Forward(inputs);

            car.Step(outputs[0], outputs[1], dt);
            time += dt;

            var (index, _) = track.Nearest(car.Position, car.LastIndex);
            car.Progress += track.AdvanceDistance(car.LastIndex, index);
            car.LastIndex = index;

            if (!track.IsOnTrack(car.Position, car.LastIndex)) car.Crashed = true;
        }
        return Evaluate(car.Progress, time, car.Crashed);
    }

    public float Evaluate(float progress, float time, bool crashed)
    {
        // Evaluation
        float fitness = progress;
        if (crashed) time /= _MaxTime;
        fitness -= time * 10;
        return fitness;
    }

    /// <summary>
    /// Generates appropriate array of weights between -0.5f and 0.5f
    /// </summary>
    private float[] GenerateRandomWeights() 
    {
        float[] weights = new float[numWeights];
        for (int i = 0; i < weights.Length; i++)
            weights[i] = rand.NextSingle() - 0.5f;

        return weights;
        
    }

    private float[] GenerateMutatedWeights(float[] weights, float mutatePercent) 
    {
        float[] mutated = new float[numWeights];
        for (int i = 0; i < numWeights; i++)
        {
            // mutates by up to mutatePercent
            mutated[i] = float.Clamp(weights[i] + (rand.NextSingle() * 2 - 1) * mutatePercent, -1, 1);
        }
        return mutated;
    }

    public static void SaveIndividual(Individual ind)
    {
        var csv = new StringBuilder();
        csv.AppendLine("ID: " + ind.individualID.ToString());
        csv.Append(" | Gen: " + ind.generationID.ToString());
        csv.Append(" | Fitness: " + ind.fitness.ToString());
        csv.Append(" | Weights:");
        for (int i = 0; i < ind.weights.Length; i++) 
            csv.AppendLine(i + ": " + ind.weights[i]);

        File.AppendAllText(AppDomain.CurrentDomain.BaseDirectory+"\\log.txt", csv.ToString());
    }
}