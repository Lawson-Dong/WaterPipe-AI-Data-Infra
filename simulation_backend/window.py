"""Shared OpenCV window. Display overlays never enter the training images."""

import cv2


class Window:
    def __init__(self, title: str):
        self.window = title
        self.visible = True
        self.presented = 0

    def show(self, image, step, info, total_steps, phase) -> bool:
        if self.visible and self.presented and cv2.getWindowProperty(self.window, cv2.WND_PROP_VISIBLE) < 1:
            self.visible = False
        if self.visible:
            state = "Success" if info.success else phase or ("Grasped" if info.grasped else "Approach")
            # Keep the status overlay out of the recorded training frames.
            display = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            cv2.putText(display, f"Step {step}/{total_steps}   {state}", (22, 38),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (252, 250, 248), 1, cv2.LINE_AA)
            cv2.imshow(self.window, display)
            key = cv2.waitKey(1)
            if self.presented == 0:
                _, _, width, height = cv2.getWindowImageRect(self.window)
                print(f"Preview window: {width} x {height} | RGB std={image.std():.2f}")
                if width < 1 or height < 1 or image.std() < 1:
                    raise RuntimeError("No visible preview frame")
            self.presented += 1
            if key == 27 or cv2.getWindowProperty(self.window, cv2.WND_PROP_VISIBLE) < 1:
                if key == 27:
                    cv2.destroyWindow(self.window)
                self.visible = False
        return self.visible

    def close(self):
        if self.presented:
            print(f"OpenGL preview: {self.presented} frames presented")
            if self.visible:
                cv2.destroyWindow(self.window)
