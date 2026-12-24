
import numpy as np
import pandas as pd

# Reproducible random data
np.random.seed(42)

records = []

# Generate data for 50 simulated machines
for machine_id in range(1, 51):

    total_cycles = 100

    for cycle in range(total_cycles):

        # Machine degradation increases over time
        degradation = cycle / total_cycles

        # Simulated sensor readings
        vibration_rms = (
            0.5 + degradation * 5
            + np.random.normal(0, 0.25)
        )

        motor_load = (
            40 + degradation * 50
            + np.random.normal(0, 3)
        )

        temperature = (
            35 + degradation * 45
            + np.random.normal(0, 2)
        )

        # Keep values within realistic simulation bounds
        vibration_rms = max(0, vibration_rms)
        motor_load = np.clip(motor_load, 0, 100)
        temperature = max(0, temperature)

        # Assign health labels
        if degradation < 0.50:
            health_status = "Healthy"

        elif degradation < 0.80:
            health_status = "Warning"

        else:
            health_status = "Critical"

        # Simulated remaining useful life
        rul_hours = max(0, (total_cycles - cycle) * 2)

        records.append({
            "machine_id": machine_id,
            "cycle": cycle,
            "vibration_rms": round(vibration_rms, 3),
            "motor_load": round(motor_load, 2),
            "temperature": round(temperature, 2),
            "health_status": health_status,
            "rul_hours": rul_hours
        })

# Convert records into a DataFrame
df = pd.DataFrame(records)

# Save dataset
df.to_csv("training_data.csv", index=False)

print("Synthetic dataset generated successfully!")
print("Total records:", len(df))

print("\nFirst 5 records:")
print(df.head())

print("\nHealth distribution:")
print(df["health_status"].value_counts())

print("\nDataset saved as training_data.csv")
