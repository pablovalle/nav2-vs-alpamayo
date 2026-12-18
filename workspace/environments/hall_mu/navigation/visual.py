"""Hall-only visibility settings and replay of the existing simulator's actual states."""
import sys
import json
import time
from pathlib import Path


def hide_robot_proxies(model):
    """Only called on the independent replay model, never the running physics model."""
    mask = (model.body_weldid[model.geom_bodyid] != 0) & (model.geom_group == 0)
    model.geom_rgba[mask, 3] = 0


def main():
    mode = sys.argv.pop(1)
    if mode == 'render':
        from rcpt_mujoco import video
        import mujoco
        from OpenGL import GL

        directory = Path(sys.argv[1])
        with (directory/'state.jsonl').open() as stream:
            total = sum(1 for _ in stream)
        fps = json.loads((directory/'trace.json').read_text())['fps']
        from conversation import ConversationOverlay, read_turns
        turns = read_turns(directory/'conversation.jsonl')
        captions = ConversationOverlay(turns, fps) if turns else None
        print(f'Conversation overlay: {len(turns)} turns (user and robot only).',flush=True)
        print(f'Rendering {total} recorded states at {fps} FPS; video duration {total/fps:.2f} s.',flush=True)
        context = mujoco.GLContext(64,64)
        try:
            context.make_current()
            print('OpenGL renderer: '+GL.glGetString(GL.GL_RENDERER).decode(),flush=True)
        finally:
            context.free()

        renderer = mujoco.Renderer
        class ProgressRenderer(renderer):
            frames = 0
            started = None
            reported = 0

            def render(self,*args,**kwargs):
                if self.started is None:self.started=time.monotonic()
                result=super().render(*args,**kwargs)
                if captions is not None:
                    result=captions.apply(result,self.frames)
                self.frames+=1
                elapsed=time.monotonic()-self.started
                if elapsed-self.reported>=5 or self.frames==total:
                    print(f'Render {self.frames}/{total} ({100*self.frames/total:.1f}%), '
                          f'{self.frames/max(elapsed,.001):.1f} frames/s',flush=True)
                    self.reported=elapsed
                return result

        mujoco.Renderer=ProgressRenderer

        load_scene = video._render_scene

        def replay_scene(*args, **kwargs):
            model, avatars = load_scene(*args, **kwargs)
            hide_robot_proxies(model)
            return model, avatars

        video._render_scene = replay_scene
        video.main()
    elif mode == 'live':
        from rcpt_mujoco import live_viewer, node

        initialize = live_viewer.LiveViewer.__init__

        def initialize_hall(self, *args, **kwargs):
            initialize(self, *args, **kwargs)
            with self.handle.lock():
                # The standalone hall viewer also hides group 0: collision shapes
                # otherwise cover the robot's detailed visual meshes.
                self.handle.opt.geomgroup[0] = 0
            self.handle.sync()

        live_viewer.LiveViewer.__init__ = initialize_hall
        sys.argv.pop(0)  # ros2 launch prefixes the original simulator executable.
        node.main()
    else:
        raise SystemExit('Expected live or render')


if __name__ == '__main__':
    main()
