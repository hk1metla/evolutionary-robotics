import pandas as pd
import matplotlib.pyplot as plt
import os # Import os to create the 'plots' directory

filename = 'fitness_log_pop50_gen1000.csv'

# Ensure a directory for plots exists
output_dir = 'plots'
os.makedirs(output_dir, exist_ok=True)

try:
    # Read the CSV file
    data = pd.read_csv(filename)

    # --- Plotting the evolution of fittest and mean Z achieved ---
    plt.figure(figsize=(12, 6))
    plt.plot(data['generation'], data['fittest_z'], label='Fittest Z Achieved')
    plt.plot(data['generation'], data['mean_z'], label='Mean Z Achieved')
    plt.xlabel('Generation')
    plt.ylabel('Z Achieved (Simulation Units)') # Added units for clarity
    plt.title('Figure 1: Evolution of Fittest and Mean Z Achieved Over Generations (Historical simulation, unverified physics)') # More descriptive title with Figure number
    plt.legend(loc='lower right') # Specify legend location for clarity
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'z_achieved_evolution.png'))
    plt.close()

    # --- Plotting the evolution of mean and max links ---
    plt.figure(figsize=(12, 6))
    plt.plot(data['generation'], data['mean_links'], label='Mean Links')
    plt.plot(data['generation'], data['max_links'], label='Max Links')
    plt.xlabel('Generation')
    plt.ylabel('Number of Links (Count)') # Added units for clarity
    plt.title('Figure 2: Evolution of Mean and Max Links Over Generations (Historical simulation, unverified physics)') # More descriptive title with Figure number
    plt.legend(loc='lower right') # Specify legend location for clarity
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'links_evolution.png'))
    plt.close()

    print(f"Graphs '{os.path.join(output_dir, 'z_achieved_evolution.png')}' and '{os.path.join(output_dir, 'links_evolution.png')}' created successfully.")

    # --- Generate summary statistics table ---
    summary_stats = data[['fittest_z', 'mean_z', 'mean_links', 'max_links']].describe()
    print("\n--- Table 1: Summary Statistics of Key Metrics ---")
    # Adding context for each row in the describe table in text explanation
    print(summary_stats)
    print("--------------------------------------------------")

except FileNotFoundError:
    print(f"Error: The file '{filename}' was not found. Please ensure it's in the same directory as this script.")
except Exception as e:
    print(f"An error occurred: {e}")