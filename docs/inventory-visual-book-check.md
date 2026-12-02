# Inventory visual book check

The inventory workflow uses the IMX500 camera and the Roboflow Serverless workflow `ok-ok-ziiym/libot` to inspect shelf images for tilted books. This detector runs only during inventory shelf scans. Library patrol captures ordinary endpoint and obstacle JPEGs and does not run the tilted-book detector.

Configure the API key in the camera service environment; never commit it. On the Raspberry Pi, run `sudo bash scripts/configure_roboflow_patrol.sh` and enter the key at the hidden prompt. The script installs the workflow SDK and segmentation dependency, configures the workflow, then restarts the camera service. The Pi must have network access to `https://serverless.roboflow.com` and the Roboflow account must have access to the workflow.

Segmentation masks with confidence at least 0.70 are measured against vertical in the image. A book angle of at least 15 degrees in three consecutive inference results creates an inventory evidence event with the JPEG, confidence, angle and shelf. This is an image-plane estimate; perspective, occlusion, shape and camera mounting can affect the measurement. Cloud calls may incur Roboflow charges. Barcode and QR scans continue to use the same camera service.
