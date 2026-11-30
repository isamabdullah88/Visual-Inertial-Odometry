import cv2

from ..camera.feature_tracks import FeatureTracks
from core import logging
import logging

def main():
    import os
    import pandas as pd
    
    logger = logging.getLogger()
    
    camdir = "../Datasets/machine_hall/MH_01_easy/mav0/cam0"
    csvpath = os.path.join(camdir, "data.csv")

    metainfo = pd.read_csv(csvpath)
    logger.info(f"Total images: {len(metainfo)}")

    imglist = metainfo.iloc[:, 1]

    tracker = FeatureTracks()


    NUM_SAMPLES = 500
    for i in range(3000, NUM_SAMPLES+3000):
        imgprevpath = f"{camdir}/data/{imglist[i-1]}"
        imgpath = f"{camdir}/data/{imglist[i]}"
        imgprev = cv2.imread(imgprevpath, cv2.IMREAD_GRAYSCALE)
        imgcurr = cv2.imread(imgpath, cv2.IMREAD_GRAYSCALE)

        tracker.track(imgprev, imgcurr)

        # p0 = features[f"frame_{i-1}"]
        # p1 = features[f"frame_{i}"]
        # print('p0: ', p0.shape)
        logger.info(f"Active features: {tracker.numactive_features()}")
        logger.info(f"Total features: {tracker.numfeatures}")
        dispimg = cv2.cvtColor(imgcurr.copy(), cv2.COLOR_GRAY2BGR)
        for j in range(tracker.numfeatures):
            feattrack = tracker.tracked_features[j]
            if not feattrack.active:
                continue

            lastpt = feattrack.get_last_point()

            x1, y1 = lastpt
            cv2.circle(dispimg, (int(x1), int(y1)), radius=3, color=(0, 0, 255), thickness=-1)

        cv2.imshow("Image", dispimg)
        cv2.waitKey(0)




if __name__ == "__main__":
    main()