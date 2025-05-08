# flake8: noqa
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import os
import glob
from matplotlib.gridspec import GridSpec
import argparse

# User configuration - Modify these parameters to customize your plots
# Set to True for columns you want to plot, False for those you want to skip
PLOT_CONFIG = {
    'Time': True,           # Always used as x-axis
    'PWM': True,            # PWM output value (1100-1900)
    'Error': True,          # Difference between target and measured value
    'Integral': True,       # Accumulated error
    'Derivative': True,     # Rate of change of error
    'PWM_error': True,      # Proportional component of PWM
    'PWM_integral': True,   # Integral component of PWM
    'PWM_derivative': True, # Derivative component of PWM
    'Measurement': True,    # Measured value
    'Saturated': False,     # Boolean indicating if PWM is saturated
    'Clamped': False,       # Boolean indicating if integral is clamped
    'PWM_ideal': True,      # Ideal PWM before saturation
}

# Plotting style configuration
STYLE_CONFIG = {
    'figure_size': (12, 10),   # Size of the figure in inches (width, height)
    'dpi': 100,                # DPI of the figure
    'grid': True,              # Show grid lines
    'line_width': 1.5,         # Line width for plots
    'marker_size': 0,          # Marker size (0 for no markers)
    'show_legend': True,       # Show legend
    'legend_location': 'best', # Legend location ('best', 'upper right', etc.)
    'time_format': 'seconds',  # 'seconds' or 'relative' (starting from 0)
    'save_figures': False,      # Whether to save figures to disk
    'output_format': 'png',    # Output format ('png', 'pdf', 'svg', etc.)
}

# Color scheme for different plots
COLORS = {
    'PWM': 'blue',
    'Error': 'red',
    'Integral': 'green',
    'Derivative': 'purple',
    'Measurement': 'orange',
    'PWM_error': 'cyan',
    'PWM_integral': 'magenta',
    'PWM_derivative': 'brown',
    'PWM_ideal': 'olive',
    'Saturated': 'gray',
    'Clamped': 'black',
}

def find_pid_files():
    """Find all PID CSV files in the data directory."""
    data_dir = "pid_data"
    if not os.path.exists(data_dir):
        os.makedirs(data_dir, exist_ok=True)
        print(f"Created directory {data_dir}, but no files found.")
        return []
    
    # Look for files in the data directory
    return sorted(glob.glob(f"{data_dir}/PID_*.csv"))

def load_pid_data(file_path):
    """Load PID data from CSV file."""
    try:
        df = pd.read_csv(file_path)
        # Convert relative time if needed
        if STYLE_CONFIG['time_format'] == 'relative':
            df['Time'] = df['Time'] - df['Time'].iloc[0]
        return df
    except Exception as e:
        print(f"Error loading {file_path}: {e}")
        return None

def plot_pid_data(df, file_path):
    """Plot PID data based on user configuration."""
    if df is None or df.empty:
        print(f"No data to plot from {file_path}")
        return
    
    # Extract PID type from filename
    pid_type = file_path.split('_')[1] if '_' in file_path else "Unknown"
    
    # Determine which columns to plot
    plot_columns = [col for col in df.columns if col in PLOT_CONFIG and PLOT_CONFIG[col] and col != 'Time']
    
    # Determine number of subplots needed
    num_plots = len(plot_columns)
    if num_plots == 0:
        print("No columns selected for plotting.")
        return
    
    # Create figure and subplots
    fig = plt.figure(figsize=STYLE_CONFIG['figure_size'], dpi=STYLE_CONFIG['dpi'])
    gs = GridSpec(num_plots, 1, figure=fig)
    
    # Plot each column in its own subplot
    for i, column in enumerate(plot_columns):
        ax = fig.add_subplot(gs[i, 0])
        ax.plot(df['Time'], df[column], 
                color=COLORS.get(column, 'blue'),
                linewidth=STYLE_CONFIG['line_width'],
                marker='o' if STYLE_CONFIG['marker_size'] > 0 else None,
                markersize=STYLE_CONFIG['marker_size'],
                label=column)
        
        ax.set_ylabel(column)
        if i == num_plots - 1:  # Last subplot
            ax.set_xlabel('Time (seconds)')
        
        if STYLE_CONFIG['grid']:
            ax.grid(True, linestyle='--', alpha=0.6)
            
        if STYLE_CONFIG['show_legend']:
            ax.legend(loc=STYLE_CONFIG['legend_location'])
        
        # Add title to the first subplot
        if i == 0:
            ax.set_title(f"PID Controller Data - {pid_type}")
    
    plt.tight_layout()
    
    # Save figure if configured
    if STYLE_CONFIG['save_figures']:
        output_file = f"{os.path.splitext(file_path)[0]}_plot.{STYLE_CONFIG['output_format']}"
        plt.savefig(output_file, format=STYLE_CONFIG['output_format'], dpi=STYLE_CONFIG['dpi'])
        print(f"Plot saved to {output_file}")
    
    return fig

def main():
    """Main function to find and plot PID data."""
    parser = argparse.ArgumentParser(description='Plot PID controller data from CSV files.')
    parser.add_argument('--file', help='Specific PID CSV file to plot (if not specified, plots the most recent file)')
    parser.add_argument('--list', action='store_true', help='List available PID CSV files')
    parser.add_argument('--all', action='store_true', help='Plot all PID CSV files')
    parser.add_argument('--data-dir', default='pid_data', help='Directory where PID data CSV files are stored')
    parser.add_argument('--plot-dir', default='pid_plots', help='Directory where plot images will be saved')
    parser.add_argument('--no-save', action='store_true', help='Display plots without saving them')
    
    args = parser.parse_args()
    
    # Set directories from command line arguments
    data_dir = args.data_dir
    plots_dir = args.plot_dir
    
    # Update config based on command line arguments
    if args.no_save:
        STYLE_CONFIG['save_figures'] = False
    
    # Find all PID files
    pid_files = find_pid_files()
    
    if not pid_files:
        print("No PID CSV files found.")
        return
    
    if args.list:
        print("Available PID CSV files:")
        for i, file in enumerate(pid_files):
            print(f"{i+1}. {file}")
        return
    
    if args.file:
        # Check if the file path is provided as-is or just the filename
        if os.path.exists(args.file):
            file_to_plot = args.file
        else:
            # Check if file exists in the data directory
            data_dir_file = os.path.join("pid_data", args.file)
            if os.path.exists(data_dir_file):
                file_to_plot = data_dir_file
            else:
                print(f"File {args.file} not found in current directory or in pid_data directory.")
                return
    elif args.all:
        files_to_plot = pid_files
    else:
        # Default: plot the most recent file
        file_to_plot = pid_files[-1]
        print(f"Plotting most recent file: {file_to_plot}")
    
    # Plot specified files
    if args.all:
        for file in files_to_plot:
            df = load_pid_data(file)
            plot_pid_data(df, file)
    else:
        df = load_pid_data(file_to_plot)
        plot_pid_data(df, file_to_plot)
    
    plt.show()

if __name__ == "__main__":
    main()