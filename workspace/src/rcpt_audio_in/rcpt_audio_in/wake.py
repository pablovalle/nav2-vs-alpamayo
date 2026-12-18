"""Wake-word (KWS) gate. `none` keeps the microphone always open; real backends come later."""


class NullWakeWord:
    always_open = True

    def process(self, frame) -> bool:
        return True


def make_wake_word(backend: str):
    if backend == 'none':
        return NullWakeWord()
    # TODO: 'openwakeword' (onnxruntime) or sherpa-onnx KWS, behind the same process(frame) -> bool interface.
    raise NotImplementedError(f'wake word backend {backend!r} is not implemented yet')
