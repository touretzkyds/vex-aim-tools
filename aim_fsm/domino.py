                if 0 < delta <= 2 * self.frame_skip:
                    previous = self._last_observations
            if (
                image_rgb.ndim != 3
                or image_rgb.shape[2] != 3
                or image_rgb.dtype != np.uint8
            ):
                raise ValueError("Expected H x W x 3 uint8 camera frame")
            frame = np.ascontiguousarray(image_rgb)
            if self.input_color == "RGB":
                rgb, bgr = frame, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            else:
                bgr, rgb = frame, cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            candidates = []
            for fallen, model in (
                (False, self.model_standing),
                (True, self.model_fallen),
            ):
                try:
                    results = model(
                        bgr,
                        conf=self.conf_threshold,
                        imgsz=self.imgsz,
                        half=self._half,
                        verbose=False,
                    )
                    candidates.extend(_candidates(results, fallen))
                except Exception:
                    log.exception(
                        "%s detector failed", "Fallen" if fallen else "Standing"
                    )
            observations = [
                self._observe(rgb, c) for c in self._select(candidates, previous)
            ]
            self._last_observations = observations
            self._last_frame_id = frame_id
            return list(observations)

    def latest_observations(self) -> list[DominoObservation]:
        with self._lock:
            return list(self._last_observations)
