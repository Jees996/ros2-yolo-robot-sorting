#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Blob Detector Parameter Tuning Tool
Test different SimpleBlobDetector parameters to improve circle detection
"""

import cv2
import json
import argparse
import os

def test_blob_detection(image_path, minThreshold=20, maxThreshold=220, minArea=80, maxArea=20000,
                       minCircularity=0.7, minConvexity=0.7, minInertiaRatio=0.2):
    """Test blob detection with given parameters."""
    
    image_bgr = cv2.imread(image_path)
    if image_bgr is None:
        print(f"ERROR: Failed to load image {image_path}")
        return
    
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    
    # Create detector with given parameters
    params = cv2.SimpleBlobDetector_Params()
    params.minThreshold = float(minThreshold)
    params.maxThreshold = float(maxThreshold)

    # Force white blobs (white circles on dark board)
    params.filterByColor = True
    params.blobColor = 255

    # Enable filters explicitly; otherwise the thresholds are ignored.
    params.filterByArea = True
    params.minArea = float(minArea)
    params.maxArea = float(maxArea)

    params.filterByCircularity = True
    params.minCircularity = float(minCircularity)

    params.filterByConvexity = True
    params.minConvexity = float(minConvexity)

    params.filterByInertia = True
    params.minInertiaRatio = float(minInertiaRatio)
    
    detector = cv2.SimpleBlobDetector_create(params)
    keypoints = detector.detect(gray)
    circles = [(kp.pt[0], kp.pt[1], kp.size) for kp in keypoints]
    
    print(f"\nParameters:")
    print(f"  minThreshold={minThreshold}, maxThreshold={maxThreshold}")
    print(f"  minArea={minArea}, maxArea={maxArea}")
    print(f"  minCircularity={minCircularity}, minConvexity={minConvexity}")
    print(f"  minInertiaRatio={minInertiaRatio}")
    print(f"  filterByColor=True, blobColor=255")
    print(f"\nResult: Detected {len(circles)} circles")
    
    # Draw results
    vis = image_bgr.copy()
    for i, (x, y, size) in enumerate(circles):
        cv2.circle(vis, (int(x), int(y)), int(size/2), (0, 255, 0), 2)
        cv2.putText(vis, str(i), (int(x)+5, int(y)-5), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 0), 1)
    
    return vis, len(circles), circles

def main():
    parser = argparse.ArgumentParser(description="Blob Detector Parameter Tuning")
    parser.add_argument("--image", type=str, required=True, help="Path to input image")
    parser.add_argument("--min-threshold", type=int, default=20, help="Min threshold for blob detection")
    parser.add_argument("--max-threshold", type=int, default=220, help="Max threshold for blob detection")
    parser.add_argument("--min-area", type=int, default=80, help="Min area for blob")
    parser.add_argument("--max-area", type=int, default=20000, help="Max area for blob")
    parser.add_argument("--min-circularity", type=float, default=0.7, help="Min circularity")
    parser.add_argument("--min-convexity", type=float, default=0.7, help="Min convexity")
    parser.add_argument("--min-inertia-ratio", type=float, default=0.2, help="Min inertia ratio")
    parser.add_argument("--output", type=str, default="blob_detection_result.png", help="Output image path")
    
    args = parser.parse_args()
    
    vis, count, circles = test_blob_detection(
        args.image,
        minThreshold=args.min_threshold,
        maxThreshold=args.max_threshold,
        minArea=args.min_area,
        maxArea=args.max_area,
        minCircularity=args.min_circularity,
        minConvexity=args.min_convexity,
        minInertiaRatio=args.min_inertia_ratio
    )
    
    if vis is not None:
        cv2.imwrite(args.output, vis)
        print(f"\nResult saved to: {args.output}")
        
        # Print circle statistics
        if circles:
            sizes = [c[2] for c in circles]
            print(f"\nCircle Statistics:")
            print(f"  Sizes: min={min(sizes):.2f}, max={max(sizes):.2f}, avg={sum(sizes)/len(sizes):.2f}")
            
            # Suggest improvements
            print(f"\nSuggestions:")
            if count < 18:
                print(f"  ⚠️ Only {count} circles detected (target: 20)")
                print(f"     - Try lowering minCircularity (current: {args.min_circularity})")
                print(f"     - Try lowering minConvexity (current: {args.min_convexity})")
                print(f"     - Try lowering minArea (current: {args.min_area})")
                print(f"     - Try increasing maxThreshold (current: {args.max_threshold})")
            elif count > 22:
                print(f"  ⚠️ Too many circles detected ({count}, target: 20)")
                print(f"     - Try raising minCircularity (current: {args.min_circularity})")
                print(f"     - Try raising minConvexity (current: {args.min_convexity})")
                print(f"     - Try raising minArea (current: {args.min_area})")
                print(f"     - Try lowering maxThreshold (current: {args.max_threshold})")
            else:
                print(f"  ✅ Good detection count ({count})")

if __name__ == "__main__":
    main()
