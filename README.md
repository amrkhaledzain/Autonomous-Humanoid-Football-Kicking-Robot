# Autonomous-Humanoid-Football-Kicking-Robot


## Team Setup & Git Workflow (SSH)

Follow this guide to set up SSH authentication from scratch, clone the repository, and push your changes on **Ubuntu** or **Windows**.

---

### 1. Install Git

# Autonomous Humanoid Football Kicking Robot
* **Ubuntu:**
  ```bash
  sudo apt update && sudo apt install -y git
  ```
* **Windows:**
  Download and install [Git for Windows](https://git-scm.com/download/win) (keep the default installation options), then open **Git Bash**.

---

### 2. Configure Your Git Identity
Run these commands once on your machine using your GitHub username and email:

```bash
git config --global user.name "Your Name"
git config --global user.email "your_email@example.com"
```

---

### 3. Generate an SSH Key (From Scratch)

Open **Terminal** (Ubuntu) or **Git Bash** (Windows) and follow these steps:

1. **Generate a new SSH key** (press `Enter` 3 times to accept the default file location and skip the passphrase):
   ```bash
   ssh-keygen -t ed25519 -C "your_email@example.com"
   ```

2. **Start the SSH agent and add your key:**
   ```bash
   eval "$(ssh-agent -s)"
   ssh-add ~/.ssh/id_ed25519
   ```

3. **Copy your public SSH key:**
   * **Ubuntu:**
     ```bash
     cat ~/.ssh/id_ed25519.pub
     ```
     *(Select and copy the entire output starting with `ssh-ed25519...`)*
   * **Windows (Git Bash):**
     ```bash
     clip < ~/.ssh/id_ed25519.pub
     ```
     *(Automatically copies the key to your clipboard)*

4. **Add the key to GitHub:**
   * Go to **GitHub.com** > **Settings** (top-right profile menu) > **SSH and GPG keys**.
   * Click **New SSH key**, give it a title (e.g., `My Laptop`), paste the key, and click **Add SSH key**.

5. **Verify the connection:**
   ```bash
   ssh -T git@github.com
   ```
   *(Type `yes` if prompted. You should see: `Hi username! You've successfully authenticated...`)*

---

### 4. Clone the Repository

Navigate to the folder where you want to store the project and run:

```bash
git clone git@github.com:amrkhaledzain/Autonomous-Humanoid-Football-Kicking-Robot.git
cd Autonomous-Humanoid-Football-Kicking-Robot
```

---

### 5. Daily Workflow: Pulling & Pushing Your Work

1. **Always pull the latest updates before starting work:**
   ```bash
   git pull origin main
   ```

2. **Create a new branch for your task (recommended):**
   ```bash
   git checkout -b feature/your-task-name
   ```

3. **Stage, commit, and push your changes:**
   ```bash
   git add .
   git commit -m "feat: describe what you changed"
   git push -u origin feature/your-task-name
   ```
   *(Or push directly to `main` if working without separate branches: `git push origin main`)*
