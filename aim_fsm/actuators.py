import asyncio
import os
import math
import time
import re
import tempfile
from math import pi, sin, cos, atan2
from pathlib import Path

from gtts import gTTS
import google.cloud
from google.cloud import texttospeech

import vex
from .geometry import wrap_angle
from .speech_chunking import chunk_speech_text, force_split_chunk
from .speech_rec import add_to_transcript

class Actuator():
    class ActuatorLocked(Exception): pass
    class ActuatorNotHeld(Exception): pass

    def __init__(self, robot, name, stop_fn = lambda : None):
        self.robot = robot
        self.name = name
        self.holder = None
        self.started = False
        self.stop_fn = stop_fn

    def __repr__(self):
        return f"<Actuator {self.name}>"

    def lock(self, node):
        if self.holder is None:
            self.holder = node
            return True
        elif self.holder is node:
            return True
        else:
            raise self.ActuatorLocked(f'{self} locked by {self.holder}')

    def unlock(self, node):
        if self.holder is node:
            self.holder = None
        else:
            raise self.ActuatorNotHeld()

    def unlock_if_held(self, node):
        "Needed if an external event shuts down a node that might have locked the actuator."
        if self.holder is node:
            self.holder = None

    def clear(self):
        self.holder = None
        self.started = False

    def status_update(self): pass

    def complete(self):
        if self.holder:
            self.holder.complete()

class DriveActuator(Actuator):
    def __init__(self, robot):
        super().__init__(robot, 'drive')
        self.arc_program = None

    def stop(self):
        self.robot.robot0.stop_all_movement()
        self.arc_program = None

    def status_update(self):
        # Bad timing can cause a just-started motion node to appear to
        # have completed because the robot isn't moving yet; we must
        # wait until robot is seen to be moving before considering
        # looking for a stopped-moving status to detect completion.
        if not self.robot.robot0.is_stopped():
            if not self.started:
                #print('drive actuator: robot started moving for', self.holder)
                self.started = True  # started moving, now wait for completion
            elif self.arc_program:
                current_x = self.robot.robot0.get_y_position()
                current_y = - self.robot.robot0.get_x_position()
                if self.arc_program.is_done(current_x, current_y):
                    self.stop()   # will cause completion once robot is stopped
        elif self.holder and self.started:  # robot has just stopped; signal completion
            #print('drive actuator signaling completion to', self.holder)
            self.holder.complete()
            self.holder = None
            self.started = False
            self.arc_program = None

    def turn(self, node, angle_rads, turn_speed=None):
        self.lock(node)
        self.started = False
        if angle_rads > 0:
            turntype = vex.TurnType.LEFT
        else:
            turntype = vex.TurnType.RIGHT
        self.robot.world_map.pause_visibility()
        #print(f'actuator turn_for({turntype}, {abs(angle_rads)*180/pi}, {turn_speed}, {vex.TurnVelocityUnits.DPS}, {False}) for {self.holder}')
        self.robot.robot0.turn_for(turntype, abs(angle_rads)*180/pi,
                                   turn_speed, vex.TurnVelocityUnits.DPS, False)

    def forward(self, node, distance_mm, drive_speed=None):
        self.lock(node)
        self.started = False
        angle_forward = 0
        self.robot.world_map.pause_visibility()
        self.robot.robot0.move_for(distance_mm, angle_forward,
                                   drive_speed, vex.DriveVelocityUnits.MMPS, False)

    def sideways(self, node, distance_mm, drive_speed=None):
        self.lock(node)
        self.started = False
        angle_leftward = -90
        self.robot.world_map.pause_visibility()
        self.robot.robot0.move_for(distance_mm, angle_leftward,
                                   drive_speed, vex.DriveVelocityUnits.MMPS, False)

    def move_for(self, node, distance_mm, angle_deg, drive_speed=None):
        self.lock(node)
        self.started = False
        self.robot.world_map.pause_visibility()
        self.robot.robot0.move_for(distance_mm, -angle_deg,
                                   drive_speed, vex.DriveVelocityUnits.MMPS, False)

    def move_at(self, node, angle_deg, drive_speed=None):
        self.lock(node)
        self.started = False
        self.robot.world_map.pause_visibility()
        self.robot.robot0.move_at(-angle_deg, drive_speed, vex.DriveVelocityUnits.MMPS)


    def move_with_vectors(self, node, xvel, yvel, rvel):
        self.lock(node)
        self.started = False
        self.robot.world_map.pause_visibility()
        self.robot.robot0.move_with_vectors(xvel, -yvel, -rvel)

    def spin_wheels(self, node, left_vel, right_vel, back_vel):
        print('*** spin_wheels is deprecated and is going away ***')
        self.lock(node)
        self.started = False
        self.robot.world_map.pause_visibility()
        self.robot.robot0.spin_wheels(left_vel, right_vel, back_vel)

    class ArcProgram():
        "Calculations for driving along an arc; used in drive_arc and status_update."
        def __init__(self, start_x, start_y, start_theta, radius, angle, distance, omega):
            self.start_x = start_x
            self.start_y = start_y
            self.start_theta = start_theta
            self.radius = radius
            self.angle = angle
            self.distance = distance
            self.omega = omega
            self.sign_omega = math.copysign(1.0, omega)

            if distance is not None:
                self.target = abs(distance) / radius   # convert to radians
            else:
                self.target = abs(angle)

            self.center_x = start_x + radius * cos(start_theta + pi/2)
            self.center_y = start_y + radius * sin(start_theta + pi/2)

            self.prev_x = start_x
            self.prev_y = start_y
            self.accumulated = 0.0
            
        def is_done(self, current_x, current_y):
            ix = self.prev_x - self.center_x
            iy = self.prev_y - self. center_y
            cx = current_x - self.center_x
            cy = current_y - self.center_y

            # atan2(cross, dot) is robust to the robot drifting off the ideal circle.
            self.accumulated += atan2(ix * cy - iy * cx, ix * cx + iy * cy)
            self.prev_x, self.prev_y = current_x, current_y

            return self.accumulated * self.sign_omega >= self.target

        def __repr__(self):
            return f'<ArcProgram ' + \
                f'start={self.start_x:.1f},{self.start_y:.1f}  ' + \
                f'theta={self.start_theta*180/pi:.1f} deg.  ' + \
                f'center={self.center_x:.1f},{self.center_y:.1f}  ' + \
                f'radius={self.radius:.1f} ' + \
                ('' if self.angle is None else f' angle={self.angle:.3f}') + \
                ('' if self.distance is None else f' distance={self.distance:.1f}') + \
                f'  target={self.target:.3f}>'


    sin60 = math.sqrt(3) / 2

    def drive_arc(self, node, radius, angle=None, distance=None, speed=1.0):
        """
        Set wheel velocities to drive the robot along a circular arc.

        radius:   Turning radius in mm. Positive = arc center to the left (CCW turn).
        angle:    Intended arc angle in radians. Mutually exclusive with distance.
        distance: Intended arc length in mm. Mutually exclusive with angle.
        speed:    Angular rate in rad/s. Default 1.0.

        Negative speed, angle, or distance each reverse the direction of travel;
        two negatives cancel. Termination is the caller's responsibility.
        """

        if angle is not None and distance is not None:
            raise ValueError("Specify angle or distance, not both.")
        if radius == 0:
            raise ValueError("radius must be nonzero.")
        if speed == 0:
            raise ValueError("speed must be nonzero.")

        if angle is not None:
            sign_term = math.copysign(1.0, angle * radius)
        elif distance is not None:
            sign_term = math.copysign(1.0, distance * radius)
        else:
            raise ValueError('Must specify either angle or distance to travel.')

        omega = speed * sign_term
        vx    = omega * radius

        self.lock(node)
        self.started = False
        self.robot.world_map.pause_visibility()

        start_x = self.robot.robot0.get_y_position()
        start_y = - self.robot.robot0.get_x_position()
        start_theta = wrap_angle(-self.robot.robot0.inertial.get_heading()/180 * pi)
        self.arc_program = self.ArcProgram(start_x, start_y, start_theta, radius,
                                           angle, distance, omega)

        wheel_distance = self.robot.kine.wheel_distance
        # v_wheel = -vx*sin(phi) + omega*r  (vy=0 for a pure arc)
        v_lf =  vx * self.sin60 - omega * wheel_distance   # phi = +60 deg
        v_rf = -vx * self.sin60 - omega * wheel_distance   # phi = -60 deg
        v_b  =                  - omega * wheel_distance   # phi = 180 deg, sin(180)=0

        self.robot.robot0.spin_wheels(v_lf, v_rf, v_b)


class _SpeechError(RuntimeError):
    pass


class SoundActuator(Actuator):
    TTS_REQUEST_TIMEOUT= 10.0        # Network timeout for a TTS request
    CHUNK_SYNTHESIS_TIMEOUT= 25.0  # Total TTS-synthesis wait time per chunk, including fallback
    CHUNK_IDLE_TIMEOUT= 5.0        # Wait for the speaker to be idle before sending a chunk
    CHUNK_START_TIMEOUT= 10.0      # Wait for audio transfer or playback to become active
    CHUNK_PLAYBACK_TIMEOUT= 20.0   # Wait for the active chunk to finish
    LISTENING_RESUME_DELAY= 2.0    # Delay before resuming the speech input

    # ---- Text-to-speech selection ------------------------------------------
    # Edit TTS_API, TTS_VOICE, and TTS_PARAMS below to choose a provider.
    # If the selected provider fails or its API key is missing, speech falls back to gTTS.
    #
    # Google Cloud TTS (uses GOOGLE_APPLICATION_CREDENTIALS):
    #   TTS_API = 'google'
    #   TTS_VOICE = 'en-US-Journey-F'
    #   TTS_PARAMS = {'language_code': 'en-US'}
    #
    # ElevenLabs (uses ELEVENLABS_API_KEY):
    #   TTS_API = 'elevenlabs'
    #   TTS_VOICE = 'yowh82B72eMNrxcxHgBh' # Lorenzo Prada - Refined Italian accent 
    #   TTS_PARAMS = {
    #       'model_id': 'eleven_multilingual_v2',
    #       'output_format': 'mp3_44100_128',
    #       'voice_settings': {
    #           'stability': 0.5,
    #           'similarity_boost': 0.75,
    #       },
    #   }
    #
    # OpenAI (uses OPENAI_API_KEY):
    #   TTS_API = 'openai'
    #   TTS_VOICE = 'alloy'   # alloy/echo/fable/onyx/nova/shimmer
    #   TTS_PARAMS = {'model': 'gpt-4o-mini-tts'}
    #
    # Active selection:
    TTS_API = 'google'
    TTS_VOICE = 'en-US-Journey-F'
    TTS_PARAMS = {'language_code': 'en-US', 'model_name': None}
    # ------------------------------------------------------------------------

    def __init__(self, robot):
        super().__init__(robot, 'sound')
        self.use_gcloud = True
        self.playing = False
        self.unpause_handle = None
        self.tts_client = None
        self._speech_request = None
        self._speech_task = None
        # Generation counters so we only accept active-to-inactive for the
        # chunk we just started, to avoid waking early or having overlapped plays.
        self._play_gen = 0
        self._active_play_gen = 0
        self._chunk_seen_active_gen = 0
        self._play_armed_at = 0.0
        # Ignore finish edges in this window after play_local_file (stale status).
        self._min_play_s = 0.25
        # ElevenLabs setup: read its key from the environment var.
        # The SDK client is created lazily on first use.
        self.eleven_api_key = os.getenv('ELEVENLABS_API_KEY')
        self.eleven_client = None
        # Google text to speech setup:
        try:
            creds = getattr(google.cloud, 'api_credentials', None)
            google_env = os.getenv('GOOGLE_APPLICATION_CREDENTIALS')
            # If no credentials, will look in GOOGLE_APPLICATION_CREDENTIALS environment var.
            if creds or google_env:
                self.tts_client = texttospeech.TextToSpeechClient(credentials = creds)
            self.tts_voice = texttospeech.VoiceSelectionParams()
            self.tts_voice.language_code="en-US"
            self.tts_voice.name="en-US-Journey-F"
            self.tts_voice.ssml_gender=texttospeech.SsmlVoiceGender.FEMALE
            self.tts_audio_config = texttospeech.AudioConfig(
                audio_encoding=texttospeech.AudioEncoding.MP3
            )
            synthesis_input = texttospeech.SynthesisInput(text="Hello")
            response = self.tts_client.synthesize_speech(
                input = synthesis_input,
                voice = self.tts_voice,
                audio_config = self.tts_audio_config
            )
        except Exception as e:
            print("Google text to speech:", e)
            self.tts_client = None
        # Cloud text-to-speech failed; use gTTs instead
        if self.tts_client is None:
            print('No Google Cloud credentials. Reverting to alternate speech synthesizer.')
            self.use_gcloud = False

    def clear(self):
        self._cancel_speech_pipeline()
        super().clear()

    def unlock(self, node):
        super().unlock(node)
        self._cancel_speech_pipeline()

    def unlock_if_held(self, node):
        if self.holder is node:
            self.unlock(node)

    def _cancel_speech_pipeline(self):
        if self._speech_request is None:
            return
        task = self._speech_task
        self._end_speech_pipeline(stop_playback=True)
        if task is not None and not task.done():
            self.robot.loop.call_soon_threadsafe(task.cancel)

    def _end_speech_pipeline(self, stop_playback=False):
        playing_chunk = self._active_play_gen != 0
        self._speech_request = None
        self._speech_task = None
        self._active_play_gen = 0
        self.playing = False
        if stop_playback and playing_chunk:
            try:
                self.robot.robot0.sound.stop()
            except Exception as error:
                print(f'*** Could not stop speech playback ({type(error).__name__}).')
        self.robot.loop.call_soon_threadsafe(self._schedule_listening_resume)

    def _schedule_listening_resume(self):
        if self._speech_request is None and hasattr(self.robot, 'speech_listener'):
            if self.unpause_handle is not None:
                self.unpause_handle.cancel()
            self.unpause_handle = self.robot.loop.call_later(
                self.LISTENING_RESUME_DELAY, self.robot.speech_listener.unpause
            )

    def status_update(self):
        active = self.robot.robot0.sound.is_active()
        if self._speech_request is not None:
            if active and self._active_play_gen:
                self._chunk_seen_active_gen = self._active_play_gen
        elif active:
            self.playing = True
        elif self.playing:
            self.playing = False
            self._schedule_listening_resume()
            self.complete()

    def say_text(self, node, text):
        if self.robot.robot0.sound.is_active():
            print ('!!! SOUND ALREADY ACTIVE !!!')
        self.lock(node)
        if self.unpause_handle:
            self.unpause_handle.cancel()
            self.unpause_handle = None
        request = object()
        self._speech_request = request
        add_to_transcript(self.robot.character_name + ": " + text)
        hacked_text = self.apply_pronunciation_hacks(text)
        self.robot.loop.call_soon_threadsafe(self.launch_text_to_mp3, node, hacked_text, request)

    def apply_pronunciation_hacks(self, text):
        "TODO: this function should use a list of substitutions that is user-extensible."
        hacked_text = re.sub(r'\bVEX\s+AIM\b', 'veks aim', text)
        return hacked_text

    def launch_text_to_mp3(self, node, text, request):
        if self._speech_request is request:
            self._speech_task = self.robot.loop.create_task(self.text_to_mp3(node, text, request))

    def _read_synthesized_chunk(self, text):
        # After a timeout or abort, the executor job can still be running.
	    # Give it its own file so late results won't overwrite playback buffers.
       
        with tempfile.NamedTemporaryFile(suffix='.mp3', delete=False) as staging:
            path = Path(staging.name)
        try:
            self.synthesize_to_file(text, path)
            return path.read_bytes()
        finally:
            path.unlink(missing_ok=True)

    async def _synthesize_async(self, chunk, index):
        loop = asyncio.get_running_loop()
        try:
            return await asyncio.wait_for(
                loop.run_in_executor(None, self._read_synthesized_chunk, chunk),
                self.CHUNK_SYNTHESIS_TIMEOUT,
            )
        except asyncio.TimeoutError as error:
            raise _SpeechError(f'chunk {index + 1}: synthesis timed out') from error
        except Exception as error:
            raise _SpeechError(
                f'chunk {index + 1}: synthesis failed ({type(error).__name__})'
            ) from error

    def _check_speech_request(self, request):
        if self._speech_request is not request:
            raise asyncio.CancelledError

    async def _wait_until_sound_idle(self, request, index):
        deadline = time.monotonic() + self.CHUNK_IDLE_TIMEOUT
        while True:
            self._check_speech_request(request)
            if not self.robot.robot0.sound.is_active():
                return
            if time.monotonic() >= deadline:
                raise _SpeechError(f'chunk {index + 1}: speaker did not become idle')
            await asyncio.sleep(0.02)

    async def _wait_for_chunk_playback(self, request, index):
        play_gen = self._active_play_gen
        deadline = time.monotonic() + self.CHUNK_START_TIMEOUT
        while self._chunk_seen_active_gen != play_gen:
            self._check_speech_request(request)
            now = time.monotonic()
            # Polling can miss a state change. 
            # After the setup window, use the direct read (earlier clip's status might be stale).
            if now - self._play_armed_at >= self._min_play_s and self.robot.robot0.sound.is_active():
                break
            if now >= deadline:
                raise _SpeechError(f'chunk {index + 1}: playback did not start')
            await asyncio.sleep(0.01)

        deadline = time.monotonic() + self.CHUNK_PLAYBACK_TIMEOUT
        while True:
            self._check_speech_request(request)
            now = time.monotonic()
            if now - self._play_armed_at >= self._min_play_s and not self.robot.robot0.sound.is_active():
                return
            if now >= deadline:
                raise _SpeechError(f'chunk {index + 1}: playback did not finish')
            await asyncio.sleep(0.01)

    @staticmethod
    async def _discard_prefetch(task):
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    async def text_to_mp3(self, node, text, request):
        """Play the entire speech in order, or end it at the first failed chunk."""
        self._check_speech_request(request)
        chunks = chunk_speech_text(text)
        if not chunks:
            self._end_speech_pipeline()
            node.complete()
            return

        temp_dir = Path(os.getenv('TEMP', '/tmp'))
        buffers = [temp_dir / 'vex_speech_a.mp3', temp_dir / 'vex_speech_b.mp3']
        prefetch = None
        failure = None
        completed = False
        index = 0

        try:
            self.robot.speech_listener.pause()
            audio = await self._synthesize_async(chunks[index], index)
            while index < len(chunks):
                self._check_speech_request(request)
                if index + 1 < len(chunks):
                    prefetch = asyncio.create_task(
                        self._synthesize_async(chunks[index + 1], index + 1)
                    )

                await self._wait_until_sound_idle(request, index)
                buffer = buffers[index % 2]
                buffer.write_bytes(audio)
                try:
                    self._play_gen += 1
                    self._active_play_gen = self._play_gen
                    self._play_armed_at = time.monotonic()
                    self.robot.robot0.sound.play_local_file(str(buffer), self.robot.sound_volume)
                except vex.aim.InvalidSoundFileException as error:
                    self._active_play_gen = 0
                    await self._discard_prefetch(prefetch)
                    prefetch = None
                    self._check_speech_request(request)

                    # The robot rejected the file before playback. Split and
                    # retry this chunk in place; preserve the rest of the text.
                    chunk = chunks[index]
                    parts = force_split_chunk(chunk)
                    if len(parts) < 2:
                        midpoint = len(chunk) // 2
                        if midpoint == 0:
                            raise _SpeechError(f'chunk {index + 1}: robot rejected the audio') from error
                        parts = [chunk[:midpoint], chunk[midpoint:]]
                    chunks[index:index + 1] = parts
                    audio = await self._synthesize_async(chunks[index], index)
                    continue

                await self._wait_for_chunk_playback(request, index)
                self._active_play_gen = 0
                index += 1
                if prefetch is not None:
                    # A failed prefetch ends the speech after the current clip finishes. We do not advance past the failed chunk.
                    audio = await prefetch
                    prefetch = None

            completed = True
        except _SpeechError as error:
            failure = str(error)
        except Exception as error:
            failure = f'chunk {index + 1}: speech playback failed ({type(error).__name__})'
        finally:
            await self._discard_prefetch(prefetch)
            if self._speech_request is request:
                self._end_speech_pipeline(stop_playback=not completed)
                if completed:
                    node.complete()
                elif failure is not None:
                    print(f'*** Speech failed: {failure}')
                    node.speech_failed(failure)
                else:
                    self.unlock_if_held(node)

    def get_tts_config(self):
        """Return the provider settings (api, voice, params) configured on this SoundActuator."""
        return self.TTS_API, self.TTS_VOICE, dict(self.TTS_PARAMS)

    def synthesize_to_file(self, text, speech_file_path):
        """Dispatch synthesis to the configured provider, with a gTTS safety net."""
        api, voice, params = self.get_tts_config()
        if api not in (None, 'google', 'elevenlabs', 'openai'):
            print(f'*** Unknown TTS_API {api!r}; using default Google/gTTS.')
            api = None
        try:
            if api == 'elevenlabs':
                self.synthesize_elevenlabs(text, speech_file_path, voice, params)
                return
            if api == 'openai':
                self.synthesize_openai(text, speech_file_path, voice, params)
                return
            # Default: Google Cloud when credentials are available.
            if self.tts_client is not None:
                self.synthesize_google(text, speech_file_path, voice, None, params)
                return
            # No Google credentials: fall through to the gTTS fallback below.
        except Exception as e:
            print(f'*** TTS provider ({api or "google"}) failed: {e}. Falling back to gTTS.')
        # Fallback synthesizer (also the normal path when no Google credentials).
        try:
            gTTS(text=text, lang='en', timeout=self.TTS_REQUEST_TIMEOUT).save(speech_file_path)
        except Exception as e:
            print(f'*** gTTS fallback failed: {e}')
            raise

    def synthesize_google(self, text, speech_file_path, voice=None, model=None, params=None):
        params = params or dict()
        voice_name = voice or params.get('voice') or self.tts_voice.name
        model_name = model or params.get('model_name') or self.tts_voice.model_name
        language_code = params.get('language_code', self.tts_voice.language_code)
        tts_voice = texttospeech.VoiceSelectionParams()
        tts_voice.language_code = language_code
        tts_voice.name = voice_name
        tts_voice.model_name = model_name
        synthesis_input = texttospeech.SynthesisInput(text=text)
        response = self.tts_client.synthesize_speech(
            input = synthesis_input,
            voice = tts_voice,
            audio_config = self.tts_audio_config,
            timeout = self.TTS_REQUEST_TIMEOUT,
            retry = None,
        )
        with open(speech_file_path, 'wb') as out:
            out.write(response.audio_content)

    def synthesize_elevenlabs(self, text, speech_file_path, voice, params):
        if not self.eleven_api_key:
            raise RuntimeError('No ELEVENLABS_API_KEY set in the environment')
        voice_id = voice or params.get('voice_id')
        if not voice_id:
            raise RuntimeError('No ElevenLabs voice id specified (TTS_VOICE)')
        if self.eleven_client is None:
            from elevenlabs.client import ElevenLabs
            self.eleven_client = ElevenLabs(api_key=self.eleven_api_key)
        model_id = params.get('model_id', 'eleven_multilingual_v2')
        output_format = params.get('output_format', 'mp3_44100_128')
        convert_kwargs = dict(
            text=text,
            voice_id=voice_id,
            model_id=model_id,
            output_format=output_format,
        )
        if 'voice_settings' in params:
            convert_kwargs['voice_settings'] = params['voice_settings']
        audio = self.eleven_client.text_to_speech.convert(
            **convert_kwargs,
            request_options={'timeout_in_seconds': self.TTS_REQUEST_TIMEOUT, 'max_retries': 0},
        )
        with open(speech_file_path, 'wb') as out:
            for chunk in audio:
                if chunk:
                    out.write(chunk)

    def synthesize_openai(self, text, speech_file_path, voice, params):
        client = getattr(getattr(self.robot, 'openai_client', None), 'client', None)
        if client is None:
            raise RuntimeError('OpenAI client unavailable (no OPENAI_API_KEY?)')
        client = client.with_options(timeout=self.TTS_REQUEST_TIMEOUT, max_retries=0)
        model = params.get('model', 'gpt-4o-mini-tts')
        voice_name = voice or params.get('voice', 'alloy')
        with client.audio.speech.with_streaming_response.create(
            model=model, voice=voice_name, input=text
        ) as response:
            response.stream_to_file(speech_file_path)

    def play_sound(self, node, sound):
        self.lock(node)
        self.robot.robot0.sound.play(sound, self.robot.sound_volume)

    def play_sound_file(self, node, filepath):
        self.lock(node)
        self.robot.robot0.sound.play_local_file(filepath, self.robot.sound_volume)

    def play_note(self, node, pitch, duration):
        self.lock(node)
        self.robot.robot0.sound.play_note(pitch, duration, self.robot.sound_volume)


class KickActuator(Actuator):
    KICK_DURATION = 0.25 # seconds

    def __init__(self, robot):
        super().__init__(robot, 'kick')

    def kick(self, node, kicktype):
        self.lock(node)
        self.robot.world_map.pause_visibility()
        self.robot.robot0.kicker.kick(kicktype)
        self.robot.loop.call_soon_threadsafe(self.set_delayed_completion)

    def place(self, node):
        self.lock(node)
        self.robot.world_map.pause_visibility()
        self.robot.robot0.kicker.place()
        self.robot.loop.call_soon_threadsafe(self.set_delayed_completion)

    def set_delayed_completion(self):
        self.robot.loop.create_task(self.delayed_completion())

    async def delayed_completion(self):
        await asyncio.sleep(self.KICK_DURATION)
        if self.holder:
            self.holder.complete()


class LEDsActuator(Actuator):
    def __init__(self, robot):
        super().__init__(robot, 'leds')
        self.NUM_LEDS = 6

    def stop(self):
        self.robot.robot0.led.on(vex.LightType.ALL_LEDS, vex.Color.TRANSPARENT)

    def set_light_color(self, node, *args):
        if len(args) == 2 or len(args) == 4:
            corrected_args = args
        else:
            corrected_args = [vex.LightType.ALL_LEDS, *args]
        self.lock(node)
        self.robot.robot0.led.on(*corrected_args)


class DisplayActuator(Actuator):
    EMOJI_NAMES =  [key for (key,value) in vars(vex.EmojiType).items()
                    if isinstance(value, vex.EmojiType)]

    EMOJI_VALUES = [v for v in vars(vex.EmojiType).values()
                    if isinstance(v, vex.EmojiType)]

    def __init__(self, robot):
        super().__init__(robot, 'display')

    def show_emoji(self, node, emoji, direction=vex.EmojiLookType.LOOK_FORWARD):
        self.lock(node)
        self.robot.robot0.screen.show_emoji(emoji, direction)
        self.current_emoji = emoji

    def hide_emoji(self, node):
        self.lock(node)
        self.robot.robot0.screen.hide_emoji()
        self.current_emoji = None
