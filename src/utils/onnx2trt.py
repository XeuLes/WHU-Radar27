import argparse
import os
import shutil
import subprocess
import sys
import tempfile


def find_trtexec():
    env_path = os.environ.get("TRTEXEC_PATH")
    if env_path:
        executable = shutil.which(env_path)
        if executable:
            return executable
        raise FileNotFoundError(f"TRTEXEC_PATH is not executable: {env_path}")

    path_trtexec = shutil.which("trtexec")
    if path_trtexec:
        return path_trtexec

    raise FileNotFoundError(
        "trtexec not found. Set TRTEXEC_PATH or add trtexec to PATH."
    )

def run_trtexec(onnx_path, save_engine_path, min_batch, opt_batch, max_batch,
                input_name, shape, fixed_fp16=False):
    command = [find_trtexec(), "--onnx=" + onnx_path]
    if fixed_fp16:
        command.extend(["--fp16",
                        "--inputIOFormats=fp16:chw",
                        "--outputIOFormats=fp32:chw",
                        "--skipInference"])
    else:
        command.extend([
            "--minShapes=" + input_name + ":" + min_batch + "x3x" + shape,
            "--optShapes=" + input_name + ":" + opt_batch + "x3x" + shape,
            "--maxShapes=" + input_name + ":" + max_batch + "x3x" + shape,
        ])

    engine_dir = os.path.dirname(os.path.abspath(save_engine_path))
    with tempfile.NamedTemporaryFile(dir=engine_dir, prefix=".trtexec-",
                                     suffix=".engine", delete=False) as engine:
        temporary_path = engine.name

    try:
        subprocess.run(command + ["--saveEngine=" + temporary_path], check=True)
        if os.path.getsize(temporary_path) == 0:
            raise RuntimeError("trtexec did not produce an engine.")
        os.replace(temporary_path, save_engine_path)
    finally:
        if os.path.exists(temporary_path):
            os.unlink(temporary_path)

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run TensorRT with specified parameters.")
    parser.add_argument("--onnx", default="", help="Path to the ONNX file.")
    parser.add_argument("--saveEngine", default="", help="Path to save the TensorRT engine file.")
    parser.add_argument("--Shape", default="224x224", help="")
    parser.add_argument("--minBatch", default="1", help="Minimum batch size for input.")
    parser.add_argument("--optBatch", default="10", help="Optimum batch size for input.")
    parser.add_argument("--maxBatch", default="20", help="Maximum batch size for input.")
    parser.add_argument("--input_name", default="input", help="Name of the input tensor.")
    parser.add_argument("--fixedFp16", action="store_true",
                        help="Build with fixed shape, FP16 input and FP32 output.")
    args = parser.parse_args()

    try:
        run_trtexec(args.onnx, args.saveEngine, args.minBatch, args.optBatch,
                    args.maxBatch, args.input_name, args.Shape, args.fixedFp16)
    except Exception as exc:
        print(exc, file=sys.stderr)
        sys.exit(1)
