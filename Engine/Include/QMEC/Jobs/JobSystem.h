#pragma once
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <functional>
#include <vector>
#include <atomic>
#include <cstddef>

namespace qmec::core
{
	class JobSystem
	{
	public:

		explicit JobSystem(std::size_t workerCount);
		~JobSystem();

		JobSystem(const JobSystem&) = delete;
		JobSystem operator=(const JobSystem&) = delete;

		void Submit(std::function<void()>);

		void WaitIdle();
		void ShutDown();

		std::size_t GetWorkerCount() const noexcept;

private:
	using job = std::function<void()>;

	std::vector<std::thread> workers_;
	std::mutex lock_;
	std::condition_variable condition_;
	std::condition_variable idle_;
	std::atomic<std::size_t> outstandingJobs_{ 0 };
	std::mutex queueMutex_;
	std::mutex idleMutex_;

	void workerLoop();

	bool stopping_ = false;


};
}