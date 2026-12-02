import pandas as pd
import matplotlib.pyplot as plt

# Load the CSV data
df = pd.read_csv('simulation_data.csv')

# Create a figure with 3 subplots stacked vertically
fig, axes = plt.subplots(3, 1, figsize=(10, 14))

# --- Panel 1: 2D Spatial Trajectory ---
axes[0].plot(df['True_X_Pos'], df['True_Y_Pos'], label='True Trajectory', color='royalblue', linewidth=2.5, zorder=3)
axes[0].scatter(df['GPS_X_Measure'], df['GPS_Y_Measure'], label='GPS Measurements', color='crimson', alpha=0.3, s=20, zorder=1)
axes[0].plot(df['Kalman_Est_X_Pos'], df['Kalman_Est_Y_Pos'], label='Kalman Estimate', color='forestgreen', linestyle='--', linewidth=2, zorder=2)
axes[0].set_title('2D Spatial Trajectory', fontsize=12, fontweight='bold')
axes[0].set_xlabel('X Position (m)')
axes[0].set_ylabel('Y Position (m)')
axes[0].legend(loc='upper left')
axes[0].grid(True, linestyle=':', alpha=0.6)
axes[0].axis('equal')

# --- Panel 2: X Position Over Time ---
axes[1].plot(df['Time'], df['True_X_Pos'], label='True X', color='royalblue', linewidth=2)
axes[1].scatter(df['Time'], df['GPS_X_Measure'], label='GPS X (Raw)', color='crimson', alpha=0.3, s=15)
axes[1].plot(df['Time'], df['Kalman_Est_X_Pos'], label='Kalman Est X', color='forestgreen', linestyle='--', linewidth=2)
axes[1].set_title('X Position vs. Time', fontsize=12, fontweight='bold')
axes[1].set_xlabel('Time (s)')
axes[1].set_ylabel('X Position (m)')
axes[1].legend(loc='upper left')
axes[1].grid(True, linestyle=':', alpha=0.6)

# --- Panel 3: Y Position Over Time ---
axes[2].plot(df['Time'], df['True_Y_Pos'], label='True Y', color='royalblue', linewidth=2)
axes[2].scatter(df['Time'], df['GPS_Y_Measure'], label='GPS Y (Raw)', color='crimson', alpha=0.3, s=15)
axes[2].plot(df['Time'], df['Kalman_Est_Y_Pos'], label='Kalman Est Y', color='forestgreen', linestyle='--', linewidth=2)
axes[2].set_title('Y Position vs. Time', fontsize=12, fontweight='bold')
axes[2].set_xlabel('Time (s)')
axes[2].set_ylabel('Y Position (m)')
axes[2].legend(loc='upper left')
axes[2].grid(True, linestyle=':', alpha=0.6)

plt.tight_layout()
plt.show()