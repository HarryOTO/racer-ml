namespace RacerML.Sim;

/// <summary>
/// A small feed-forward network: inputs -> one hidden layer (tanh) -> outputs (tanh).
/// It only turns inputs into outputs using whatever weights it is given.
/// </summary>
public class NeuralNetwork
{
    public int InputCount { get; }
    public int HiddenCount { get; }
    public int OutputCount { get; }

    public int WeightCount => CountWeights(InputCount, HiddenCount, OutputCount);

    private readonly float[] _weights;
    private readonly float[] _hidden;
    private readonly float[] _output;

    public NeuralNetwork(int inputCount, int hiddenCount, int outputCount)
    {
        InputCount = inputCount;
        HiddenCount = hiddenCount;
        OutputCount = outputCount;

        _weights = new float[CountWeights(inputCount, hiddenCount, outputCount)];
        _hidden = new float[hiddenCount];
        _output = new float[outputCount];
    }

    public static int CountWeights(int inputs, int hidden, int outputs)
    {
        return (inputs + 1) * hidden + (hidden + 1) * outputs;
    }

    /// <summary>Copies the given weights into the network.</summary>
    public void SetWeights(IReadOnlyList<float> weights)
    {
        if (weights.Count != _weights.Length)
            throw new ArgumentException($"Expected {_weights.Length} weights but got {weights.Count}.");

        for (int i = 0; i < _weights.Length; i++)
            _weights[i] = weights[i];
    }

    /// <summary>Returns a copy of the weights (this is what gets saved to a file).</summary>
    public float[] GetWeights() => (float[])_weights.Clone();

    /// <summary>
    /// Runs the network. Inputs should already be scaled to a small range such as 0 to 1.
    /// Outputs are in -1 to 1. The returned array is reused on every call to avoid allocating
    /// during training, so read the values you need before calling Forward again.
    /// </summary>
    public float[] Forward(float[] inputs)
    {
        if (inputs.Length != InputCount)
            throw new ArgumentException($"Expected {InputCount} inputs but got {inputs.Length}.");

        // Weight layout: for each hidden neuron, its input weights then its bias;
        // then for each output neuron, its hidden weights then its bias.
        int w = 0;

        for (int j = 0; j < HiddenCount; j++)
        {
            float sum = 0f;
            for (int i = 0; i < InputCount; i++)
                sum += inputs[i] * _weights[w++];
            sum += _weights[w++];                 // bias
            _hidden[j] = MathF.Tanh(sum);
        }

        for (int k = 0; k < OutputCount; k++)
        {
            float sum = 0f;
            for (int j = 0; j < HiddenCount; j++)
                sum += _hidden[j] * _weights[w++];
            sum += _weights[w++];                 // bias
            _output[k] = MathF.Tanh(sum);
        }

        return _output;
    }
}