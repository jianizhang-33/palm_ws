# Prompts

I built this project with help from an AI assistant (Claude). These are the questions that really mattered, and the useful answers I got.

## Setup

**How do I open my teacher's container again?**
Docker is not installed on Windows. It runs inside WSL2 Ubuntu, so `docker ps -a` has to be run there. To work in a container, start it with `docker start <name>`, then in VS Code use "Dev Containers: Attach to Running Container".

**Are the files in the container local, or can other people see them?**
They are local. The teacher's image is public on Docker Hub, but my changes stay on my computer unless I push them somewhere.

**Where do my files actually live?**
There are three layers: Windows → WSL Ubuntu → Docker container. My workspace `~/palm_ws` is in WSL, and the container shares the same home folder. To check which side a terminal is on: `[ -f /.dockerenv ] && echo container`.

**Can my new workspace use the ROS environment in the teacher's container?**
Yes, because the folder is shared. But I build only inside the container (ROS 2 Humble). WSL has Jazzy, and mixing the two breaks the build.

**Can I push to GitHub from inside the container?**
Yes. But it should be a new repo of its own, not inside the teacher's workspace. VS Code passes my GitHub login into the container.

## Hand detection

**How do I use the webcam from WSL / Docker?**
WSL2 cannot use a USB webcam without usbipd-win and a custom kernel. A simpler way: a small Python script on Windows reads the webcam and streams it over HTTP (MJPEG), and the ROS node reads that stream.

**The camera page worked once, then stopped loading. Why?**
VS Code saw `127.0.0.1:8080` printed in the terminal and automatically forwarded that port, so it took port 8080 from my camera server. Fix: turn off "Remote: Auto Forward Ports" in VS Code.

## Robot control

**How do I send hand movement to the UR simulation?**
With MoveIt Servo: it takes velocity commands (`TwistStamped`) for the TCP and turns them into joint positions. It needs `forward_position_controller`, which I can choose when launching: `initial_joint_controller:=forward_position_controller`.

**My first version worked like a joystick, but I wanted the TCP to follow my hand.**
Follow mode: when the hand appears, remember where the hand and the TCP are. Then TCP target = TCP start + scale × (hand − hand start). The current TCP position comes from TF, and a simple P-controller turns the difference into a velocity for Servo.

**`ros2 node list` returns nothing, or `ros2 control list_controllers` hangs.**
The ROS 2 daemon was stuck. `ros2 daemon stop` and then `ros2 daemon start` fixed it.

**The robot doesn't move, and Servo says "Very close to a singularity".**
The simulated arm starts pointing straight up, which is a singularity. Move it to a ready pose first, for example `[0, -1.57, 1.57, -1.57, -1.57, 0]`.

**After moving to the ready pose, the arm jumps back when hand control starts.**
Servo's smoothing filter still remembered the old pose. The right order is: stop Servo → move to the ready pose → start Servo again. `palm_teleop` now does this by itself at start-up.
