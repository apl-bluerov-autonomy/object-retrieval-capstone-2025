import matplotlib.pyplot as plt
import pandas as pd
import os
import glob
import argparse
# flake8: noqa

# Configuration for which columns to plot by default and their scaling
PLOT_CONFIG = {
    'PWM': True,
    'Error': True,
    'Integral': False, 
    'Derivative': False,
    'Saturated': False,
    'Clamped': False,
    'Measurement': False,
    'PWM_ideal': False,
    'PWM_error': False,
    'PWM_derivative': False,
    'PWM_integral': False
}

# Default scaling factors for columns that often need scaling
SCALE_CONFIG = {
    'Error': 20.0,
    'Derivative': 5.0,
    'Integral': 0.5
}

# Colors for different data series
COLORS = {
    'PWM': 'blue',
    'Error': 'red',
    'Integral': 'green',
    'Derivative': 'purple',
    'Measurement': 'orange',
    'PWM_ideal': 'cyan',
    'PWM_error': 'magenta',
    'PWM_derivative': 'brown',
    'PWM_integral': 'olive'
}

def find_pid_files():
    """Find all PID CSV files in the data directory."""
    data_dir = "pid_data"
    if not os.path.exists(data_dir):
        os.makedirs(data_dir, exist_ok=True)
        print(f"Created directory {data_dir}, but no files found.")
        return []
    
    return sorted(glob.glob(f"{data_dir}/PID_*.csv"))

def load_pid_data(file_path):
    """Load PID data from CSV file and normalize time to start from 0."""
    try:
        df = pd.read_csv(file_path)
<<<<<<< HEAD
        
        # Normalize time to start from 0
        if 'Time' in df.columns and not df.empty:
            start_time = df['Time'].iloc[0]
            df['Time'] = df['Time'] - start_time
            
=======

        if 'Time' in df.columns and not df.empty:
            start_time = df['Time'].iloc[0]
            df['Time'] = df['Time'] - start_time

>>>>>>> 6c6b014 (Cleaned up code again and fixed some issues in the main function)
        return df
    
    except Exception as e:
        print(f"Error loading {file_path}: {e}")
        return None

def plot_pid_data(df, file_path, kp=None, columns=None, scale_factors=None):
    """
    Plot PID data on a single plot.
    
    Args:
        df (DataFrame): DataFrame containing PID data
        file_path (str): Path to the CSV file
        kp (float): Proportional gain value to display in title
        columns (list): List of columns to plot (None for default configuration)
        scale_factors (dict): Dictionary of scaling factors for specific columns
    """
    if df is None or df.empty:
        print(f"No data to plot from {file_path}")
        return None
    
    # Extract controller type from filename and remove file extension
    base_filename = os.path.basename(file_path)
    controller_type = base_filename.split('_')[1] if '_' in base_filename else "Unknown"
    controller_type = controller_type.replace('.csv', '')
    
    # Determine which columns to plot based on configuration or user selection
    if columns is None:
        plot_columns = [col for col in df.columns if col in PLOT_CONFIG and PLOT_CONFIG[col]]
    else:
        plot_columns = columns
    
    # Create figure and axis
    fig, ax = plt.subplots(figsize=(12, 8))
    
    # Plot each data series
    for column in plot_columns:
        if column in df.columns and column != 'Time':
            # Apply scaling if needed
            scale = 1.0
            if scale_factors and column in scale_factors:
                scale = scale_factors[column]
            elif column in SCALE_CONFIG:
                scale = SCALE_CONFIG[column]
            
            # Plot with appropriate scaling and label
            if scale != 1.0:
                ax.plot(df['Time'], df[column] * scale, 
                        color=COLORS.get(column, 'blue'),
                        linewidth=2, label=f"{column} (x{scale})")
            else:
                ax.plot(df['Time'], df[column], 
                        color=COLORS.get(column, 'blue'),
                        linewidth=2, label=column)
    
    # Title includes controller type and Kp value if provided
    title = f"PID Controller - {controller_type}"
    if kp is not None:
        title += f" (Kp = {kp})"
    ax.set_title(title, fontsize=14)
    
    # Add grid and labels
    ax.grid(True, linestyle='--', alpha=0.7)
    ax.set_xlabel('Time (seconds)', fontsize=12)
    ax.set_ylabel('Values', fontsize=12)
    ax.legend(loc='best')
    
    # Adjust layout
    plt.tight_layout()
    return fig

def parse_scale_args(scale_args):
    """Parse scale arguments of form 'column:factor'."""
    scale_dict = {}
    if scale_args:
        for arg in scale_args:
            if ':' in arg:
                col, factor = arg.split(':', 1)
                try:
                    scale_dict[col] = float(factor)
                except ValueError:
                    print(f"Warning: Invalid scale factor for {col}: {factor}")
    return scale_dict

def main():
    """Main function to find and plot PID data."""
    parser = argparse.ArgumentParser(description='Plot PID controller data from CSV files.')
    parser.add_argument('filename', help='Filename of the PID CSV file to plot (can be just the name if in pid_data directory)')
    parser.add_argument('--list', action='store_true', help='List available PID CSV files instead of plotting')
    parser.add_argument('--columns', nargs='+', help='Columns to plot (space-separated)')
    parser.add_argument('--kp', type=float, help='Proportional gain value to display in title')
    parser.add_argument('--scale', nargs='+', help='Scale factors in format "column:factor" (e.g., Error:10)')
    parser.add_argument('--save', action='store_true', help='Save the plot to a file')
    
    args = parser.parse_args()
    
    # Find PID files
    pid_files = find_pid_files()
    
    if not pid_files:
        print("No PID CSV files found.")
        return
    
    if args.list:
        print("Available PID CSV files:")
        for i, file in enumerate(pid_files):
            print(f"{i+1}. {os.path.basename(file)}")
        return
    
    # Parse scale factors
    scale_factors = parse_scale_args(args.scale)
    
    # Determine which file to plot
    file_to_plot = None
    
    # Check if full path exists
    if os.path.exists(args.filename):
        file_to_plot = args.filename
    else:
        # Check if file exists in the pid_data directory
        data_dir_file = os.path.join("pid_data", args.filename)
        if os.path.exists(data_dir_file):
            file_to_plot = data_dir_file
        else:
            # Try to match partial filename from pid_data directory
            matching_files = [f for f in pid_files if os.path.basename(f).startswith(args.filename)]
            if matching_files:
                file_to_plot = matching_files[0]
                print(f"Found matching file: {file_to_plot}")
            else:
                print(f"File not found: {args.filename}")
                print("Available files:")
                for f in pid_files:
                    print(f"  {os.path.basename(f)}")
                return
    
    # Load and plot the data
    df = load_pid_data(file_to_plot)
    fig = plot_pid_data(df, file_to_plot, kp=args.kp, columns=args.columns, scale_factors=scale_factors)
    
    if fig:
        # Save figure if requested
        if args.save:
            output_dir = "pid_plots"
            os.makedirs(output_dir, exist_ok=True)
            base_name = os.path.splitext(os.path.basename(file_to_plot))[0]
            output_file = f"{output_dir}/{base_name}_plot.png"
            fig.savefig(output_file, format="png", dpi=150)
            print(f"Plot saved to {output_file}")
        
        # Show the plot
        plt.show()

if __name__ == "__main__":
    main()