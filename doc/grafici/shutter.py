import pandas as pd
import matplotlib.pyplot as plt

roll_df = pd.read_csv('roll-shut.csv')
glob_df = pd.read_csv('glob-shut.csv')

t_att = roll_df['timestamp']
x_att = roll_df['x value']

fig, ax = plt.subplots(figsize=(10, 4))
for topic, group in roll_df.groupby('topic'):
    ax.plot(group['timestamp'], group['value'], label=topic, alpha=0.8)
ax.set_title('Coordinata X di un volo con drone dotato di camera rolling shutter')
ax.set_xlabel('Timestamp [s]')
ax.set_ylabel('Distanza [m]')
ax.legend()
ax.grid(True, linestyle='--', alpha=0.7)
plt.show()


fig, ax = plt.subplots(figsize=(10, 4))
for topic, group in glob_df.groupby('topic'):
    ax.plot(group['timestamp'], group['value'], label=topic, alpha=0.8)
ax.set_title('Coordinata X di un volo con drone dotato di camera global shutter')
ax.set_xlabel('Timestamp [s]')
ax.set_ylabel('Distanza [m]')
ax.legend()
ax.grid(True, linestyle='--', alpha=0.7)
plt.show()