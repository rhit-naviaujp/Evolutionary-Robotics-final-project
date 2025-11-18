import numpy as np
import matplotlib.pyplot as plt
import glob
import os

all_histories = []
final_fitnesses = []
for i in range(5):
    hist = np.load("bothbatch4/history_%d.npy" % i)
    all_histories.append(hist)
    final_fitnesses.append(hist[-1])   # best fitness at final generation
    
plt.figure(figsize=(10, 6))
for i, hist in enumerate(all_histories):
    plt.plot(hist, alpha=0.5, label=f"Run {i}")
    
plt.title("Best Fitness Over Generations for All Runs")
plt.xlabel("Generation")
plt.ylabel("Fitness")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()

plt.figure(figsize=(8, 6))
plt.hist(final_fitnesses, bins=10, edgecolor="black")

plt.title("Histogram of Final Best Fitnesses")
plt.xlabel("Final Best Fitness")
plt.ylabel("Count")
plt.grid(True)
plt.tight_layout()
plt.show()