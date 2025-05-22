import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import glob
import os
from matplotlib.gridspec import GridSpec

def combine_png_plots():
    """Combine existing PNG files from pid_plots directory into a 2x2 grid."""
    # Find all PNG files in the pid_plots directory
    plot_files = sorted(glob.glob("pid_plots/*.png"))
    
    # Take up to 4 files
    if len(plot_files) > 4:
        plot_files = plot_files[-4:]  # Use 4 most recent files
    
    if len(plot_files) == 0:
        print("No PNG files found in pid_plots directory")
        return
    
    # Create figure with grid
    fig = plt.figure(figsize=(16, 12))
    gs = GridSpec(2, 2, figure=fig)
    
    # Add each image to the grid
    for i, plot_file in enumerate(plot_files):
        if i >= 4:
            break
            
        # Determine grid position
        row = i // 2
        col = i % 2
        
        # Create subplot
        ax = fig.add_subplot(gs[row, col])
        
        # Read and display the image
        img = mpimg.imread(plot_file)
        ax.imshow(img)
        ax.axis('off')  # Hide axes
        
        # Add title based on filename
        basename = os.path.basename(plot_file)
        title = basename.replace("PID_", "").replace("_plot.png", "").replace("_", " ").title()
        ax.set_title(title)
    
    # Handle case with fewer than 4 files
    for i in range(len(plot_files), 4):
        row = i // 2
        col = i % 2
        ax = fig.add_subplot(gs[row, col])
        ax.axis('off')
    
    plt.tight_layout()
    
    # Save combined plot
    output_file = "pid_plots/combined_grid.png"
    plt.savefig(output_file, dpi=150)
    print(f"Combined plot saved to {output_file}")
    
    plt.show()

if __name__ == "__main__":
    combine_png_plots()