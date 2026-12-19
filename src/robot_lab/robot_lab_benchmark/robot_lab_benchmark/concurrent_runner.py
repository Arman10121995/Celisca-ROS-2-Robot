"""Real concurrent launch/capture jobs with isolated domains and owned cleanup.

Process completion and telemetry are recorded separately from mission success.
This implementation replaces neither historical artifacts nor mission gates.
"""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid


@dataclass
class RunSpec:
    command: list
    duration_s: float = 30.
    startup_timeout_s: float = 300.
    max_rss_mb: float = 4096.
    max_cpu_percent: float = 800.
    max_log_mb: float = 64.
    task_command: list = field(default_factory=list)
    selection: dict = field(default_factory=dict)
    seed: int = 42
    record_bag: bool = False
    readiness_topic: str = '/clock'
    # How long the readiness stream may pause before the job is stopped.  A
    # shared world loading many members can hold Gazebo's clock longer.
    readiness_stall_s: float = 10.
    workload: dict = field(default_factory=dict)

    def validate(self):
        for name in ('command', 'task_command'):
            command = getattr(self, name)
            if not isinstance(command, list) or any(not isinstance(part, str) or '\x00' in part for part in command):
                raise ValueError(name+' must be a list of literal executable arguments')
        if not self.command:
            raise ValueError('A real launch command is required')
        if not isinstance(self.seed, int) or isinstance(self.seed, bool) or not 0 <= self.seed < 2**31:
            raise ValueError('Requested seed must be an integer within 0–2147483647.')
        if self.workload:
            from .workload_contract import validate_workload
            self.workload = validate_workload(self.workload)
            if self.task_command:
                raise ValueError('Choose the built-in Nav2 workload or an external task command.')
            if self.workload['schema']=='robot_lab.fleet_workload.v1':
                if 'shared_world.launch.py' not in self.command or 'navigation:=true' not in self.command:
                    raise ValueError('Fleet workloads require the actual shared-world navigation launch.')
            elif self.workload['schema']=='robot_lab.extension_workload.v1':
                workflow=self.workload['workflow']; task=self.workload['task']
                if workflow=='aerial_swarm' and 'aerial_swarm.launch.py' not in self.command:
                    raise ValueError('Aerial workload requires the actual shared multi-FCU launch.')
                if workflow=='gait' and 'gait_simulator.launch.py' not in self.command and 'mode:=gait' not in self.command:
                    raise ValueError('Gait workload requires its native simulator launch.')
                if workflow=='marine' and not any(flag in self.command for flag in ('mode:=marine','marine_simulator.launch.py','auv_simulator.launch.py')):
                    raise ValueError('Marine workload requires native marine navigation.')
                if workflow=='gait' and not any(flag in self.command for flag in (('task:=nav','gait_task:=nav') if task=='navigation' else ('task:=slam','gait_task:=slam','task:=3d_slam','gait_task:=3d_slam'))):
                    raise ValueError('Gait launch task must match navigation or map acquisition.')
            elif not any(flag in self.command for flag in ('mode:=nav', 'native_task:=nav')):
                raise ValueError('The built-in Nav2 workload requires the actual navigation launch workflow.')
        if self.readiness_topic not in ('/clock', '/px4/odometry', '/aerial_swarm/state'):
            raise ValueError('Readiness uses actual /clock or PX4 FCU /px4/odometry messages')
        for name in ('duration_s', 'startup_timeout_s', 'max_rss_mb', 'max_cpu_percent', 'max_log_mb', 'readiness_stall_s'):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name+' must be positive and finite')
            setattr(self, name, value)
        if self.duration_s > 3600 or self.startup_timeout_s > 600:
            raise ValueError('Use bounded jobs: duration <=3600 s and startup <=600 s')


def write_json(path, value):
    temporary = path.with_suffix('.new')
    temporary.write_text(json.dumps(value, indent=2, default=str)+'\n')
    temporary.replace(path)


def source_provenance():
    here = Path(__file__).resolve()
    record = dict(module_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in (here, here.with_name('telemetry_recorder.py'), here.with_name('nav2_workload.py'),
                     here.with_name('fleet_workload.py'),here.with_name('fleet_reset.py'),here.with_name('extension_workload.py'),
                     here.with_name('extension_contract.py'),here.with_name('extension_result.py'),here.with_name('workload_contract.py'))}, scope='Coordinator, recorder, scoped reset and actual Nav2/fleet/native-extension workloads; external task sources remain separate')
    repository = next((parent for parent in here.parents if (parent/'.git').exists()), None)
    if repository:
        try:
            def git(*arguments):
                return subprocess.check_output(['git', *arguments], cwd=repository, timeout=10)
            record.update(repository=str(repository), base_revision=git('rev-parse', 'HEAD').decode().strip(),
                working_tree_status=git('status', '--porcelain').decode(),
                tracked_diff_sha256=hashlib.sha256(git('diff', '--binary', 'HEAD')).hexdigest())
        except (OSError, subprocess.SubprocessError) as exc:
            record['error'] = str(exc)
    return record


# Backends whose robot_lab adapters publish exact sensors: nothing in the
# simulator draws random numbers, so there is no seed to apply.  Seeded
# disturbances there come from the sensor-fault relay's scenario seed.
EXACT_SENSOR_SIMULATORS = ('mujoco', 'pybullet', 'isaac')


def apply_simulator_seed(command, seed):
    """(command, record) with the job seed applied where the plant has a seed contract.

    Gazebo takes ``sim_seed:=<seed>`` (world_with_seed seeds its shared
    random generator before the sensor systems load).  A command that already
    names a different sim_seed is refused, so a run never records one seed
    while simulating with another.
    """
    if 'simulated_robot.launch.py' not in command:
        return command, dict(applied=False, reason='launch has no simulator seed contract')
    simulators = [part.split(':=', 1)[1] for part in command if part.startswith('simulator:=')]
    simulator = simulators[-1] if simulators else 'gazebo'
    if simulator in EXACT_SENSOR_SIMULATORS:
        return command, dict(applied=False, simulator=simulator,
                             reason='exact sensors, no simulator random source; fault relays carry their scenario seed')
    if simulator != 'gazebo':
        return command, dict(applied=False, simulator=simulator, reason='no seed contract for this simulator')
    given = [part.split(':=', 1)[1] for part in command if part.startswith('sim_seed:=')]
    if given and any(value != str(seed) for value in given):
        raise ValueError('sim_seed:=%s in the command conflicts with the job seed %d' % (given[-1], seed))
    if not given:
        command = command + ['sim_seed:=%d' % seed]
    return command, dict(applied=True, simulator='gazebo', argument='sim_seed', value=seed)


class ConcurrentRunner:
    def __init__(self, output, max_concurrent=2, notify=None):
        self.output = Path(output).resolve()
        if not str(self.output).startswith('/workspace/'):
            raise ValueError('Experiment artifacts must stay on the workspace SSD')
        self.output.mkdir(parents=True, exist_ok=True)
        if self.output.stat().st_dev == Path('/').stat().st_dev:
            raise ValueError('Refusing experiment artifacts on internal storage')
        if not 1 <= max_concurrent <= 4:
            raise ValueError('Choose one to four concurrent jobs')
        self.parallelism, self.notify = max_concurrent, notify or (lambda _: None)
        runtime = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
        self.leases = runtime/'experiment_domains'
        self.leases.mkdir(parents=True, exist_ok=True)
        if self.leases.stat().st_dev == Path('/').stat().st_dev:
            raise ValueError('Experiment leases must stay on the workspace SSD')
        self.provenance = source_provenance()
        self.jobs, self.lock = {}, threading.Lock()
        self.cancel_all = threading.Event()

    def cancel(self, job_id=None):
        if job_id is None:
            self.cancel_all.set()
        with self.lock:
            for key, job in self.jobs.items():
                if job_id is None or key == job_id:
                    job['cancel'].set()

    def reset(self, job_id):
        with self.lock:
            job = self.jobs.get(job_id)
            if not job or not job.get('ready') or job['cancel'].is_set():
                raise ValueError('Reset requires a ready owned run')
            # A finished workload's result stands: resetting a run that is
            # already cleaning up would invalidate a measured outcome and
            # address a plant that is shutting down (V7, 2026-12-01).
            if job.get('finished') or (job.get('task') is not None and job['task'].poll() is not None):
                raise ValueError('The run has finished; its result stands and there is nothing to reset')
            if job.get('workload_schema')=='robot_lab.extension_workload.v1':
                raise ValueError('Cancel and relaunch native extension sessions; a physical teleport would invalidate their FCU/contact/map estimators.')
            fleet_reset=job.get('reset_kind')=='fleet' or job.get('workload_schema')=='robot_lab.fleet_workload.v1'
            if job.get('resetting'):raise ValueError('A reset is already running')
            job['resetting']=True
            task=job.get('task')
            environment = job['environment'].copy()
            directory = job['directory']
            job['workload_invalidated'] = True
        try:
            if task is not None and task.poll() is None:
                try:os.killpg(task.pid,signal.SIGINT);task.wait(timeout=12.)
                except ProcessLookupError:pass
                except subprocess.TimeoutExpired:
                    raise ValueError('Workload must release control before resetting the plant')
            reset_path=directory/('reset-'+str(time.time_ns())+'.json')
            command=([sys.executable,'-m','robot_lab_benchmark.fleet_reset','--output',str(reset_path)] if fleet_reset else
                ['ros2','service','call','/robot_lab/reset','std_srvs/srv/Trigger','{}'])
            process = subprocess.Popen(command, env=environment, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, text=True, start_new_session=True)
            try:
                stdout, stderr = process.communicate(timeout=40 if fleet_reset else 30)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                stdout, stderr = process.communicate()
                stderr += '\nReset response timed out.'
            response = dict(returncode=process.returncode, stdout=stdout, stderr=stderr,
                            scope='Real domain-scoped service response; caller must inspect success acknowledgement')
            if fleet_reset and reset_path.is_file():response['physical_reset']=json.loads(reset_path.read_text())
            write_json(directory/('reset-response-'+str(time.time_ns())+'.json'), response)
            return response
        finally:
            with self.lock:job['resetting']=False

    def domain_lease(self):
        for domain in range(20, 120):
            handle = (self.leases/('domain-'+str(domain)+'.lock')).open('a')
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return domain, handle
            except BlockingIOError:
                handle.close()
        raise RuntimeError('No free experiment-domain lease')

    def run(self, specifications):
        for specification in specifications:
            specification.validate()
        if self.parallelism > 1 and sum('robot_model:=px4_x500' in spec.command for spec in specifications) > 1:
            raise ValueError('PX4 instance 0 shares MAVLink port 14580; queue multiple X500 jobs with Parallel=1')
        with ThreadPoolExecutor(max_workers=self.parallelism) as pool:
            futures = [pool.submit(self.execute, specification) for specification in specifications]
            return [future.result() for future in futures]

    def execute(self, specification):
        import psutil
        identifier = uuid.uuid4().hex
        directory = self.output/identifier
        directory.mkdir()
        cancel = threading.Event()
        processes, handles, observed = [], [], {}
        try:
            domain, lease = self.domain_lease()
        except Exception as exc:
            result = dict(id=identifier, state='failed', error=str(exc), output=str(directory),
                mission_result=None, command=specification.command, source=self.provenance)
            write_json(directory/'run.json', result)
            self.notify(dict(result))
            return result
        try:
            command, seed_record = apply_simulator_seed(specification.command, specification.seed)
        except ValueError as exc:
            result = dict(id=identifier, state='failed', error=str(exc), output=str(directory),
                mission_result=None, command=specification.command, source=self.provenance)
            write_json(directory/'run.json', result)
            self.notify(dict(result))
            lease.close()
            return result
        partition = 'robot_lab_'+identifier
        environment = dict(os.environ, ROS_DOMAIN_ID=str(domain), IGN_PARTITION=partition,
            GZ_PARTITION=partition, ROS_LOG_DIR=str(directory/'ros_logs'),
            ROBOT_LAB_EXPERIMENT_ID=identifier, ROBOT_LAB_EXPERIMENT_SEED=str(specification.seed),
            ROBOT_LAB_SIMULATOR_SEED_APPLIED=json.dumps(seed_record),
            ROBOT_LAB_EXPERIMENT_OUTPUT=str(directory))
        result = dict(id=identifier, state='starting', ros_domain_id=domain, partition=partition,
            command=command, task_command=specification.task_command,
            workload=specification.workload or None,
            selection=specification.selection, seed_requested=specification.seed,
            readiness_topic=specification.readiness_topic, readiness_stall_s=specification.readiness_stall_s,
            source=self.provenance, requested_budgets=dict(duration_s=specification.duration_s,
                startup_timeout_s=specification.startup_timeout_s, max_rss_mb=specification.max_rss_mb,
                max_cpu_percent=specification.max_cpu_percent, max_artifact_mb=specification.max_log_mb),
            simulator_seed=seed_record,
            seed_scope='Recorded and exposed to workload; applied to the plant where simulator_seed.applied',
            mission_result=None, output=str(directory), qualification='implementation; validation pending')
        job = dict(cancel=cancel, environment=environment, directory=directory, ready=False,
                   workload_schema=specification.workload.get('schema'),
                   reset_kind='fleet' if 'shared_world.launch.py' in specification.command else 'single')
        with self.lock:
            self.jobs[identifier] = job
        resources = (directory/'resources.jsonl').open('w', buffering=1)

        def launch(command, label):
            log = (directory/(label+'.log')).open('w')
            handles.append(log)
            process = subprocess.Popen(command, env=environment, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(process)
            try:
                tracked = psutil.Process(process.pid)
                tracked.cpu_percent(None)
                observed[(tracked.pid, tracked.create_time())] = tracked
            except psutil.NoSuchProcess:
                pass
            return process

        started = time.monotonic()
        ready_at = None
        task = None
        try:
            write_json(directory/'run.json', result)
            if specification.workload:
                producer_name = ('fleet_workload' if specification.workload['schema'] == 'robot_lab.fleet_workload.v1'
                                 else 'extension_workload' if specification.workload['schema'] == 'robot_lab.extension_workload.v1'
                                 else 'nav2_workload')
                producer_source = Path(__file__).with_name(producer_name+'.py').read_bytes()
                producer_hash = hashlib.sha256(producer_source).hexdigest()
                (directory/'workload-producer.py').write_bytes(producer_source)
                result['workload_producer_sha256'] = producer_hash
                write_json(directory/'workload.json', dict(specification.workload,
                    selection=specification.selection, launch_command=command,
                    expected_producer_sha256=producer_hash))
            if self.cancel_all.is_set():
                result['state'] = 'canceled'
                return result
            plant = launch(command, 'launch')
            recorder = launch([sys.executable, '-m', 'robot_lab_benchmark.telemetry_recorder',
                '--output', str(directory)], 'recorder')
            if specification.record_bag:
                launch(['ros2', 'bag', 'record', '-o', str(directory/'bag'),
                        '/clock', '/odom/ground_truth', '/odom', '/scan', '/joint_states',
                        '/px4/odometry', '/px4/odometry_truth'], 'bag')
            overload = 0
            while True:
                now = time.monotonic()
                cpu, rss = 0., 0
                for root in processes:
                    try:
                        parent = psutil.Process(root.pid)
                        for process in [parent, *parent.children(recursive=True)]:
                            identity = (process.pid, process.create_time())
                            if identity not in observed:
                                observed[identity] = process
                    except (psutil.NoSuchProcess, psutil.AccessDenied):
                        pass
                alive = []
                for identity, process in list(observed.items()):
                    try:
                        if process.create_time() != identity[1] or not process.is_running():
                            continue
                        cpu += process.cpu_percent(None)
                        rss += process.memory_info().rss
                        alive.append(process.pid)
                    except (psutil.NoSuchProcess, psutil.AccessDenied):
                        pass
                resources.write(json.dumps(dict(monotonic=now, cpu_percent=cpu,
                    rss_mb=rss/1024**2, pids=alive, gpu_usage=None))+'\n')
                summary_path = directory/'telemetry-summary.json'
                summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
                if ready_at is None and summary.get('topic_counts', {}).get(specification.readiness_topic, 0) >= 2:
                    ready_at = now
                    job['ready'] = True
                    result['state'] = 'capturing'
                    if specification.task_command:
                        task = launch(specification.task_command, 'task')
                    elif specification.workload:
                        module = 'robot_lab_benchmark.'+producer_name
                        workload_command = [sys.executable, '-m', module,
                            '--spec', str(directory/'workload.json')]
                        result['executed_task_command'] = workload_command
                        task = launch(workload_command, 'task')
                    with self.lock:job['task']=task
                    write_json(directory/'run.json', result)
                    self.notify(dict(result))
                if cancel.is_set() or self.cancel_all.is_set():
                    result['state'] = 'canceled'
                    break
                if plant.poll() is not None or recorder.poll() is not None:
                    result['state'] = 'process_exited'
                    break
                # Bound telemetry, bag and ROS logs as well as process stdout.
                log_bytes = sum(path.stat().st_size for path in directory.rglob('*') if path.is_file())
                overloaded = rss/1024**2 > specification.max_rss_mb or cpu > specification.max_cpu_percent
                overload = overload+1 if overloaded else 0
                if overload >= 3 or log_bytes > specification.max_log_mb*1024**2:
                    result['state'] = 'resource_budget_exceeded'
                    break
                if ready_at is None and now-started > specification.startup_timeout_s:
                    result['state'] = 'startup_timeout'
                    break
                if ready_at is not None and now-ready_at >= specification.duration_s:
                    result['state'] = 'capture_completed'
                    break
                if task is not None and task.poll() is not None and not job.get('resetting'):
                    result['state'] = 'task_process_completed'
                    result['task_returncode'] = task.returncode
                    break
                if ready_at is not None and now-summary.get('last_topic_monotonic', {}).get(specification.readiness_topic, now) > specification.readiness_stall_s:
                    result['state'] = 'readiness_stream_stalled'
                    break
                time.sleep(.25)
        except Exception as exc:
            result['state'], result['error'] = 'failed', str(exc)
        finally:
            with self.lock:
                job['finished'] = True
            def surviving():
                alive = []
                for (pid, birth), process in observed.items():
                    try:
                        if (process.create_time() == birth and process.is_running()
                                and process.status() != psutil.STATUS_ZOMBIE):
                            alive.append(pid)
                    except (psutil.NoSuchProcess, psutil.AccessDenied):
                        pass
                return alive

            # Signal only tracked process groups, retaining PID birth times to
            # avoid signaling a reused PID or the GUI/coordinator's own group.
            for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
                groups = {p.pid for p in processes if p.poll() is None}
                for (pid, birth), process in observed.items():
                    try:
                        if process.create_time() == birth and process.is_running():
                            groups.add(os.getpgid(pid))
                    except (psutil.NoSuchProcess, psutil.AccessDenied, ProcessLookupError):
                        pass
                for group in groups - {os.getpgrp(), os.getpid()}:
                    try:
                        os.killpg(group, sig)
                    except OSError as exc:
                        result.setdefault('cleanup_errors', []).append(str(exc))
                deadline = time.monotonic()+grace
                while time.monotonic() < deadline and (any(p.poll() is None for p in processes) or surviving()):
                    time.sleep(.1)
            result['process_returncodes'] = [process.poll() for process in processes]
            result['wall_duration_s'] = time.monotonic()-started
            try:
                result['telemetry'] = json.loads(summary_path.read_text()) if 'summary_path' in locals() and summary_path.is_file() else None
            except (OSError, ValueError) as exc:
                result['telemetry'], result['telemetry_error'] = None, str(exc)
            result['observed_surviving_pids'] = surviving()
            result['cleanup_complete'] = not result['observed_surviving_pids'] and all(p.poll() is not None for p in processes)
            result['mission_result'] = None
            if specification.workload:
                try:
                    from .workload_contract import read_result
                    result['mission_result'], result['mission_result_error'] = read_result(directory,
                        identifier, domain, specification.workload, job.get('workload_invalidated', False))
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    result['mission_result_error'] = str(exc)
            write_json(directory/'run.json', result)
            resources.close()
            for handle in handles:
                handle.close()
            lease.close()
            with self.lock:
                self.jobs.pop(identifier, None)
            self.notify(dict(result))
        return result


def main():
    import argparse
    from .replay_manifest import load_specifications, write_manifest
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('specifications', type=Path, nargs='+',
                        help='experiment manifests (GUI or CLI), RunSpec JSON lists, run.json files or run folders to replay')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--parallel', type=int, default=2)
    parser.add_argument('--write-manifest', type=Path,
                        help='write the loaded jobs as one experiment manifest (the GUI queue loads it)')
    options = parser.parse_args()
    specifications = [specification for path in options.specifications for specification in load_specifications(path)]
    if options.write_manifest:
        write_manifest(options.write_manifest, specifications, 'cli')
        print('wrote %d jobs to %s' % (len(specifications), options.write_manifest))
        if options.output is None:
            return
    if options.output is None:
        parser.error('--output is required to run the jobs')
    runner = ConcurrentRunner(options.output, options.parallel, lambda result: print(json.dumps(result), flush=True))
    def stop(_signal, _frame):
        runner.cancel()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    results = runner.run(specifications)
    def completed(result):
        if not result.get('cleanup_complete'):
            return False
        if result.get('workload'):
            return (result['state'] == 'task_process_completed'
                and bool((result.get('mission_result') or {}).get('success')))
        return result['state'] == 'capture_completed' or (
            result['state'] == 'task_process_completed' and result.get('task_returncode') == 0)
    raise SystemExit(0 if all(map(completed, results)) else 1)


if __name__ == '__main__':
    main()
