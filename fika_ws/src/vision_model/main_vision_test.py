
from pathlib import Path
from devices.coffee_vision import CoffeeVision


# Project paths
PROJECT_ROOT = Path(__file__).resolve().parent

MODEL_PATH = (
    PROJECT_ROOT
    / "vision_models"
    / "yoloPose"
    / "best.pt"
)

CALIBRATION_DIR = (
    PROJECT_ROOT
    / "vision_models"
    / "calibration_new_board"
)


# Camera configuration
CAMERA_INDEX = 0
CAMERA_WIDTH = 1920
CAMERA_HEIGHT = 1080

CONFIDENCE_THRESHOLD = 0.80


# Verification configuration
MAX_VERIFICATIONS = 50
VERIFICATION_INTERVAL_S = 0.5


def main():
    vision = CoffeeVision(
        model_path=MODEL_PATH,
        calibration_dir=CALIBRATION_DIR,
        camera_index=CAMERA_INDEX,
        camera_width=CAMERA_WIDTH,
        camera_height=CAMERA_HEIGHT,
        confidence_threshold=CONFIDENCE_THRESHOLD,
    )

    try:
        # Initialize the vision system
        vision.initialize()

        # Check camera connection
        if not vision.check_camera_connection():
            raise RuntimeError("Camera connection check failed")

        print("Camera connection verified.")

        # Run object verification
        result = vision.run_verification(
            max_attempts=MAX_VERIFICATIONS,
            verification_interval_s=VERIFICATION_INTERVAL_S,
            show_window=True,
            stop_on_success=True,
        )

        # Display final results
        print("\n========== FINAL VERIFICATION ==========")
        print("KETTLE =", result["VERIFICATION"]["KETTLE"])
        print("C_CUP  =", result["VERIFICATION"]["C_CUP"])
        print("H_CUP  =", result["VERIFICATION"]["H_CUP"])
        print("Success:", result["success"])
        print("Attempts:", result["attempts"])
        print("Reason:", result["reason"])

    except KeyboardInterrupt:
        print("\nVerification interrupted by user.")

    finally:
        vision.close()


if __name__ == "__main__":
    main()
