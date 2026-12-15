"""Hand-drawn pixel labels for the four 640x480 camera screenshots in data/.

Per image: `positive` polygons are table-top pixels (class 1), `ignore` shapes are pixels we do not
label (the bowl lying on the table, and the blurry boundary between table and background).
Everything else in the image is class 0 (floor, sky, bookshelf, the other table, trash can, ...).
"""

IMAGES = {
    # table top of the light-wood cafe table (the robot's target)
    "train.png": {
        "positive": [[(160, 373), (365, 344), (560, 394), (312, 463)]],
        "ignore_ellipses": [(341, 375, 36, 17)],  # bowl: cx, cy, rx, ry
    },
    "train2.png": {
        "positive": [[(2, 324), (38, 320), (200, 318), (200, 324), (180, 346), (2, 350)]],
        "ignore_ellipses": [(100, 326, 24, 9)],  # bowl
    },
    # no cafe table in these two: everything is class 0
    "book-shelf.png": {"positive": [], "ignore_ellipses": []},
    "other-table.png": {"positive": [], "ignore_ellipses": []},
}

IGNORE_BORDER_PX = 4  # width of the unlabelled band around each positive polygon
