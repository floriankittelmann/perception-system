import numpy as np
import torch

def preprocess_image(img, device):
    img = img.transpose((2, 0, 1))
    img = np.ascontiguousarray(img)
    img = torch.from_numpy(img).float().to(device)
    img /= 255
    img = torch.unsqueeze(img, 0)
    return img