Module {
	name: 'simulation'
	description: 'Explicit-lifetime deterministic virtual clock, fault injection, binary trace replay, simulated network/disk adapters, discrete-event simulation with ODE/symplectic integrators, and robotics simulator receipts for V'
	version: '0.2.1'
	license: 'MIT'
	author: 'Lukasz Radkiewicz'
	repo_url: 'https://github.com/radoxv/simulation'
	repo_branch: 'main'
	dependencies: [
		'https://github.com/radoxv/base',
		'https://github.com/radoxv/memory',
		'https://github.com/radoxv/kernels',
		'https://github.com/radoxv/codec',
		'https://github.com/radoxv/collections',
		'https://github.com/radoxv/tasks',
		'https://github.com/radoxv/storage',
		'https://github.com/radoxv/state',
	]
}
